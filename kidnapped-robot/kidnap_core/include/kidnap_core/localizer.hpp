#pragma once

#include <optional>
#include <random>
#include <vector>

#include "kidnap_core/grid_map.hpp"
#include "kidnap_core/pose.hpp"

namespace kidnap_core
{

/// One turn of a lidar in the centre of the robot. Angle 0 is ahead, positive to the left.
struct Scan
{
  double angle_min{0.0};        // rad
  double angle_increment{0.0};  // rad
  std::vector<double> ranges;   // m, infinite where nothing was hit
};

struct LocalizerConfig
{
  int particles{3000};
  int beams{60};                  // of a scan, evenly spread
  double min_move{0.10};          // m, a shorter move brings nothing new
  double min_turn{0.10};          // rad, the same for a turn
  double noise_per_metre{0.10};   // m, and rad, of a move
  double noise_per_radian{0.10};  // rad, of a turn
  double sigma{0.10};             // m, how far a beam usually ends from the obstacle on the map
  double outlier{0.10};           // weight of a beam that fits nothing, one that fits has 1
  double trust{0.06};             // beams and scans repeat each other: this share of them counts
  int guesses{200000};            // poses tried in a search of the whole map
  double hit{0.20};               // m, a beam that ends closer to an obstacle fits the map
  double lost_fit{0.75};          // the robot doubts its pose if fewer of the beams fit
  int patience{4};                // scans in a row that must fit badly before it searches again
  double sure_share{0.80};        // of the particles that must agree for it to be sure
};

struct Estimate
{
  Pose pose;
  double share{0.0};  // of the particles that agree with the pose
  double fit{0.0};    // share of the beams that fit the map from there
  bool sure{false};
};

/// Finds the robot on a map with a particle filter.
///
/// It doubts itself: when the scans stop fitting the map where it believes to be, the robot was
/// kidnapped or was wrong all along, and it searches the whole map for places that fit what it
/// sees now. Several such places, such as rooms that look the same, stay alive side by side until
/// one of them stops fitting.
class Localizer
{
public:
  explicit Localizer(GridMap map, const LocalizerConfig & config = {}, unsigned seed = 1);

  /// The robot is told where it is. Without this it searches at the first scan.
  void place(const Pose & pose);

  /// Take in a scan and the odometry of the same moment; true if the robot moved enough for it.
  bool update(const Pose & odometry, const Scan & scan);

  const Estimate & estimate() const {return estimate_;}
  const std::vector<Pose> & particles() const {return particles_;}
  int searches() const {return searches_;}

private:
  struct Beam
  {
    double x;
    double y;
  };

  std::vector<Beam> choose_beams(const Scan & scan) const;
  double log_weight(const Pose & pose, const std::vector<Beam> & beams, double sigma) const;
  double fit(const Pose & pose, const std::vector<Beam> & beams) const;
  void move(const Pose & step);
  void weigh(const std::vector<Beam> & beams);
  void search(const std::vector<Beam> & beams);
  /// Shift a pose until the beams fit no better from anywhere close by.
  Pose refine(Pose pose, const std::vector<Beam> & beams) const;
  void resample(const std::vector<Pose> & poses, const std::vector<double> & weights);
  Estimate summarize(const std::vector<Beam> & beams) const;

  GridMap map_;
  LocalizerConfig config_;
  std::mt19937 random_;
  std::vector<Pose> particles_;  // empty while the robot has no idea
  std::vector<double> weights_;  // of the particles, together 1
  std::optional<Pose> odometry_;  // at the last update
  Estimate estimate_;
  int doubts_{0};
  int searches_{0};
};

}  // namespace kidnap_core
