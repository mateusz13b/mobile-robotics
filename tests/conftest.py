def pytest_configure(config):
    config.addinivalue_line('markers', 'ros: opt-in ROS 2 integration (RUN_ROS_TESTS=1)')
