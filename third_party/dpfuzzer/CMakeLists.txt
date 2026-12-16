cmake_minimum_required(VERSION 3.0.2)
project(dpfuzzer)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/dp_scenario.py
  scripts/dp_sites.py
  scripts/dp_detector.py
  scripts/dp_erf.py
  scripts/dp_generator.py
  scripts/dp_fuzz.py
  scripts/dp_report.py
  scripts/dp_executor.py
  scripts/dp_fuel_executor.py
  scripts/dp_swarm_executor.py
  scripts/dp_run_swarm.py
  scripts/dp_run_case.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
