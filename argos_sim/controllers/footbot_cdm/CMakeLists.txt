add_library(footbot_cdm SHARED footbot_cdm.h footbot_cdm.cpp)
target_link_libraries(footbot_cdm
  argos3core_simulator
  argos3plugin_simulator_footbot
  argos3plugin_simulator_genericrobot)
