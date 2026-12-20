cmake_minimum_required(VERSION 3.16)
project(elbo_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch meshes urdf LICENSES
  DESTINATION share/${PROJECT_NAME}
)
install(FILES ATTRIBUTION.md README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(description_test test/test_description.py TIMEOUT 60)
  ament_add_pytest_test(calibration_test test/test_calibration.py TIMEOUT 240)
  ament_add_pytest_test(real_launch_test test/test_real_launch.py TIMEOUT 60)
  ament_add_pytest_test(sim_urdf_test test/test_sim_urdf.py TIMEOUT 60)
endif()

ament_package()
