cmake_minimum_required(VERSION 3.19)
project(CollectingRobotControlPanel LANGUAGES CXX)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets Multimedia)

qt_standard_project_setup()
set(CMAKE_AUTORCC ON)

qt_add_executable(CollectingRobotControlPanel
    WIN32 MACOSX_BUNDLE

    widgets/clickSoundFilter.h widgets/clickSoundFilter.cpp
    widgets/MCPushButton.h widgets/MCPushButton.cpp
    widgets/MCRadioButton.h widgets/MCRadioButton.cpp
    widgets/MCLineEdit.h widgets/MCLineEdit.cpp
    widgets/MCLabel.h widgets/MCLabel.cpp
    widgets/MCSlider.h widgets/MCSlider.cpp
    widgets/MCTabWidget.h widgets/MCTabWidget.cpp
    widgets/netStatusIcon.h widgets/netStatusIcon.cpp

    src/main.cpp

    include/RobotClient.h src/RobotClient.cpp

    ui/mainWidget.ui include/mainWidget.h src/mainWidget.cpp
    res.qrc
)

target_include_directories(CollectingRobotControlPanel
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/widgets)

set_target_properties(CollectingRobotControlPanel PROPERTIES
    AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui
)

target_link_libraries(CollectingRobotControlPanel
    PRIVATE
        Qt::Core
        Qt::Widgets
        Qt::Multimedia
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
