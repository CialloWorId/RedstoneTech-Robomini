cmake_minimum_required(VERSION 3.19)
project(CollectingRobotControlPanel LANGUAGES CXX)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets)

qt_standard_project_setup()

qt_add_executable(CollectingRobotControlPanel
    WIN32 MACOSX_BUNDLE
    main.cpp
    mainWidget.cpp
    mainWidget.h
    mainWidget.ui
    connectWidget.ui
    connectWidget.h
    connectWidget.cpp
)

target_link_libraries(CollectingRobotControlPanel
    PRIVATE
        Qt::Core
        Qt::Widgets
)

install(TARGETS CollectingRobotControlPanel
    BUNDLE  DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

qt_generate_deploy_app_script(
    TARGET CollectingRobotControlPanel
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR
)
install(SCRIPT ${deploy_script})
