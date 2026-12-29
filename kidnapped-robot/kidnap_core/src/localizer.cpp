#include "kidnap_core/localizer.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <unordered_map>
#include <utility>

namespace kidnap_core
{

namespace
{
constexpr double kAgreeDistance = 0.5;          // m, particles closer than this mean one place
constexpr double kAgreeAngle = 0.5;             // rad
constexpr double kSearchSigma = 0.20;           // m, guesses are sparse and miss by about this
constexpr std::size_t kPlaces = 40;             // that a search looks at more closely

bool agree(const Pose & a, const Pose & b)
{
  return std::hypot(a.x - b.x, a.y - b.y) <= kAgreeDistance &&
         std::abs(wrap(a.heading - b.heading)) <= kAgreeAngle;
}
}  // namespace

Localizer::Localizer(GridMap map, const LocalizerConfig & config, unsigned seed)
: map_(std::move(map)), config_(config), random_(seed)
{
}

void Localizer::place(const Pose & pose)
{
  std::normal_distribution<double> metres(0.0, 0.1), radians(0.0, 0.05);
  particles_.assign(config_.particles, pose);
  for (Pose & p : particles_) {
    p = {p.x + metres(random_), p.y + metres(random_), wrap(p.heading + radians(random_))};
  }
  weights_.assign(config_.particles, 1.0 / config_.particles);
  odometry_.reset();
  doubts_ = 0;
  estimate_ = {pose, 1.0, 1.0, true};
}

bool Localizer::update(const Pose & odometry, const Scan & scan)
{
  const auto beams = choose_beams(scan);
  if (beams.empty()) {return false;}
  if (!odometry_) {
    odometry_ = odometry;
  } else {
    const Pose step = between(*odometry_, odometry);
    if (std::hypot(step.x, step.y) < config_.min_move &&
      std::abs(step.heading) < config_.min_turn)
    {
      return false;
    }
    odometry_ = odometry;
    move(step);
  }

  if (particles_.empty()) {
    search(beams);
  } else {
    weigh(beams);
  }
  estimate_ = summarize(beams);

  doubts_ = estimate_.fit < config_.lost_fit ? doubts_ + 1 : 0;
  if (doubts_ >= config_.patience) {
    search(beams);
    estimate_ = summarize(beams);
    doubts_ = 0;
  }
  estimate_.sure = doubts_ == 0 && estimate_.share >= config_.sure_share &&
    estimate_.fit >= config_.lost_fit;
  return true;
}

std::vector<Localizer::Beam> Localizer::choose_beams(const Scan & scan) const
{
  std::vector<Beam> beams;
  const std::size_t every = std::max<std::size_t>(1, scan.ranges.size() / config_.beams);
  for (std::size_t i = 0; i < scan.ranges.size(); i += every) {
    if (!std::isfinite(scan.ranges[i])) {continue;}
    const double angle = scan.angle_min + i * scan.angle_increment;
    beams.push_back({scan.ranges[i] * std::cos(angle), scan.ranges[i] * std::sin(angle)});
  }
  return beams;
}

double Localizer::log_weight(
  const Pose & pose, const std::vector<Beam> & beams, double sigma) const
{
  const double c = std::cos(pose.heading), s = std::sin(pose.heading);
  double sum = 0;
  for (const Beam & b : beams) {
    const double d = map_.distance(pose.x + c * b.x - s * b.y, pose.y + s * b.x + c * b.y) / sigma;
    sum += std::log(config_.outlier + (1 - config_.outlier) * std::exp(-0.5 * d * d));
  }
  return sum * config_.trust;
}

double Localizer::fit(const Pose & pose, const std::vector<Beam> & beams) const
{
  const double c = std::cos(pose.heading), s = std::sin(pose.heading);
  const auto hits = std::count_if(
    beams.begin(), beams.end(), [&](const Beam & b) {
      return map_.distance(pose.x + c * b.x - s * b.y, pose.y + s * b.x + c * b.y) < config_.hit;
    });
  return static_cast<double>(hits) / beams.size();
}

void Localizer::move(const Pose & step)
{
  const double way = std::hypot(step.x, step.y), turn = std::abs(step.heading);
  std::normal_distribution<double> metres(0.0, 0.01 + config_.noise_per_metre * way);
  std::normal_distribution<double> radians(
    0.0, 0.01 + config_.noise_per_metre * way + config_.noise_per_radian * turn);
  for (Pose & p : particles_) {
    p = compose(
      p, {step.x + metres(random_), step.y + metres(random_), step.heading + radians(random_)});
  }
}

void Localizer::weigh(const std::vector<Beam> & beams)
{
  std::vector<double> logs(particles_.size());
  for (std::size_t i = 0; i < logs.size(); ++i) {
    logs[i] = std::log(weights_[i]) + log_weight(particles_[i], beams, config_.sigma);
  }
  const double best = *std::max_element(logs.begin(), logs.end());
  double sum = 0, squares = 0;
  for (std::size_t i = 0; i < logs.size(); ++i) {
    // The floor keeps a hopeless particle from becoming minus infinity.
    weights_[i] = std::max(std::exp(logs[i] - best), 1e-100);
    sum += weights_[i];
  }
  for (double & weight : weights_) {
    weight /= sum;
    squares += weight * weight;
  }
  // Every resampling loses a little of what cannot be told apart yet, so only do it when most
  // of the weight is on few particles.
  if (1 / squares < 0.5 * config_.particles) {resample(particles_, weights_);}
}

void Localizer::search(const std::vector<Beam> & beams)
{
  ++searches_;
  const auto & places = map_.free();
  if (places.empty()) {return;}
  std::uniform_int_distribution<std::size_t> place(0, places.size() - 1);
  std::uniform_real_distribution<double> within(-map_.resolution() / 2, map_.resolution() / 2);
  std::uniform_real_distribution<double> heading(-M_PI, M_PI);
  std::vector<std::pair<double, Pose>> guesses(config_.guesses);
  for (auto & [weight, pose] : guesses) {
    const auto & at = places[place(random_)];
    pose = {at.x + within(random_), at.y + within(random_), heading(random_)};
    weight = log_weight(pose, beams, kSearchSigma);
  }
  std::sort(
    guesses.begin(), guesses.end(), [](const auto & a, const auto & b) {
      return a.first > b.first;
    });

  // Many good guesses mean the same place. What counts is how well a place fits, not how many
  // guesses happened to be near it, or rooms that look the same would not get the same share.
  std::vector<Pose> found;
  const auto is_new = [&found](const Pose & pose) {
      return std::none_of(
        found.begin(), found.end(), [&pose](const Pose & other) {return agree(pose, other);});
    };
  for (const auto & guess : guesses) {
    if (found.size() == kPlaces) {break;}
    if (is_new(guess.second)) {found.push_back(guess.second);}
  }
  const std::vector<Pose> rough = std::exchange(found, {});
  std::vector<double> weights;
  for (const Pose & pose : rough) {
    const Pose better = refine(pose, beams);
    if (!is_new(better)) {continue;}
    found.push_back(better);
    weights.push_back(std::exp(log_weight(better, beams, config_.sigma)));
  }
  resample(found, weights);
  std::normal_distribution<double> metres(0.0, 0.05), radians(0.0, 0.03);
  for (Pose & p : particles_) {
    p = {p.x + metres(random_), p.y + metres(random_), wrap(p.heading + radians(random_))};
  }
}

Pose Localizer::refine(Pose pose, const std::vector<Beam> & beams) const
{
  double best = log_weight(pose, beams, config_.sigma);
  for (double step = 0.10; step > 0.01; step /= 2) {
    for (bool improved = true; improved; ) {
      improved = false;
      const Pose centre = pose;
      for (const Pose & way : {Pose{step, 0, 0}, {-step, 0, 0}, {0, step, 0}, {0, -step, 0},
          {0, 0, step / 2}, {0, 0, -step / 2}})
      {
        const Pose next = compose(centre, way);
        const double weight = log_weight(next, beams, config_.sigma);
        if (weight > best + 1e-9) {
          best = weight;
          pose = next;
          improved = true;
        }
      }
    }
  }
  return pose;
}

void Localizer::resample(const std::vector<Pose> & poses, const std::vector<double> & weights)
{
  std::vector<double> until(weights.size());
  std::partial_sum(weights.begin(), weights.end(), until.begin());
  // Evenly spaced picks lose less variety than independent ones.
  const double step = until.back() / config_.particles;
  double at = std::uniform_real_distribution<double>(0.0, step)(random_);
  std::vector<Pose> chosen;
  chosen.reserve(config_.particles);
  std::size_t i = 0;
  for (int k = 0; k < config_.particles; ++k, at += step) {
    while (i + 1 < until.size() && until[i] < at) {++i;}
    chosen.push_back(poses[i]);
  }
  particles_ = std::move(chosen);
  weights_.assign(config_.particles, 1.0 / config_.particles);
}

Estimate Localizer::summarize(const std::vector<Beam> & beams) const
{
  // The fullest box of places and headings, then the mean of all particles around it.
  std::unordered_map<long, double> boxes;
  const Pose * fullest = nullptr;
  double most = 0;
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    const Pose & p = particles_[i];
    const long column = std::lround(p.x / kAgreeDistance), row = std::lround(p.y / kAgreeDistance);
    const long turn = std::lround((p.heading + M_PI) / kAgreeAngle);
    const double weight = boxes[(row * 10007 + column) * 16 + turn] += weights_[i];
    if (weight > most) {
      most = weight;
      fullest = &p;
    }
  }
  if (!fullest) {return {};}
  Pose centre = *fullest;
  double share = 0;
  for (int round = 0; round < 2; ++round) {
    double x = 0, y = 0, c = 0, s = 0, sum = 0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
      const Pose & p = particles_[i];
      if (!agree(p, centre)) {continue;}
      const double w = weights_[i];
      x += w * p.x, y += w * p.y, c += w * std::cos(p.heading), s += w * std::sin(p.heading);
      sum += w;
    }
    if (!(sum > 0)) {break;}
    centre = {x / sum, y / sum, std::atan2(s, c)};
    share = sum;
  }
  return {centre, share, fit(centre, beams), false};
}

}  // namespace kidnap_core
