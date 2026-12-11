rock_find_cmake(Boost REQUIRED COMPONENTS thread)

# Uses the first module found, in this order. The module is unversioned up to SDFormat 6
# and again from SDFormat 16 on.
pkg_search_module(SDFORMAT REQUIRED sdformat sdformat9 sdformat12 sdformat14 sdformat15)
# SDFORMAT_MODULE_NAME needs CMake >= 3.16. Distributions with older CMake (Ubuntu 18.04,
# Debian buster) only ship SDFormat <= 6, whose module is the unversioned "sdformat".
if(NOT SDFORMAT_MODULE_NAME)
  set(SDFORMAT_MODULE_NAME sdformat)
endif()

rock_library(kdl_parser SOURCES kdl_parser.cpp RobotModelFormat.cpp sdf.cpp
                        HEADERS kdl_parser.hpp RobotModelFormat.hpp
                        DEPS_PKGCONFIG
			  eigen3 
			  orocos-kdl 
			  base-lib 
			  tinyxml
                          urdfdom_headers 
			  urdfdom
                          ${SDFORMAT_MODULE_NAME}
)
