cmake_minimum_required(VERSION 3.19)
project(CollectingRobotControlPanel LANGUAGES CXX)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets)

qt_standard_project_setup()

qt_add_executable(CollectingRobotControlPanel
    WIN32 MACOSX_BUNDLE
    ui/mainWidget.ui ui/connectWidget.ui
    include/mainWidget.h include/connectWidget.h include/logWidget.h
    src/main.cpp src/mainWidget.cpp src/connectWidget.cpp src/logWidget.cpp
)

target_include_directories(CollectingRobotControlPanel
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

set_target_properties(CollectingRobotControlPanel PROPERTIES
    AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui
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
