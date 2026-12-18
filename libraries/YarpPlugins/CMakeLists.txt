# FIXME: workaround to overcome upstream breaking changes.
set(ALLOW_DEVICE_PARAM_PARSER_GENERATION ON CACHE BOOL "Allow YARP to (re)build device param parsers")

# YARP devices.
add_subdirectory(CanBusBroker)
add_subdirectory(CanBusHico)
add_subdirectory(CanBusPeak)
add_subdirectory(CanBusSocket)
add_subdirectory(CuiAbsolute)
add_subdirectory(EmulatedControlBoard)
add_subdirectory(FakeJoint)
add_subdirectory(JointCalibrator)
add_subdirectory(Jr3Mbed)
add_subdirectory(Jr3Pci)
add_subdirectory(LacqueyFetch)
add_subdirectory(PhidgetSpatial)
add_subdirectory(TechnosoftIpos)
add_subdirectory(TextilesHand)

# Port monitor plugins.
add_subdirectory(PortMonitorPlugins)
