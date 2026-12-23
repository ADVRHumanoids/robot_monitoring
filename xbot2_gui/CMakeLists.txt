cmake_minimum_required(VERSION 3.20)
project(xbot2_gui VERSION ${robot_monitoring_VERSION})

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 COMPONENTS
    Qml
    Core
    Gui
    Quick
    Quick3D
    WebSockets
    Widgets
    QuickControls2
    Network
    ShaderTools
    # DataVisualization
    TextToSpeech
    Graphs
    REQUIRED
)

find_package(Qt6 COMPONENTS GamepadLegacy)

if(NOT EMSCRIPTEN)

    find_package(Qt6 COMPONENTS
        WebView
        REQUIRED
    )

endif()

if(WIN32)
    option(XBOT2_GUI_WITH_WEBENGINE "Build with Qt WebEngine support" ON)
else()
    option(XBOT2_GUI_WITH_WEBENGINE "Build with Qt WebEngine support" ON)
endif()

if(XBOT2_GUI_WITH_WEBENGINE AND NOT EMSCRIPTEN AND NOT ANDROID)

    find_package(Qt6 COMPONENTS
        WebEngineQuick
        REQUIRED
    )
endif()

qt_standard_project_setup(REQUIRES 6.10)

## ui main
qt_add_executable(xbot2_gui main.cpp testdriver.h testdriver.cpp)

set_property(TARGET xbot2_gui APPEND PROPERTY QT_ANDROID_PACKAGE_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/android)

set_source_files_properties(SharedData1.qml PROPERTIES
    QT_QML_SINGLETON_TYPE TRUE
)

qt_add_qml_module(xbot2_gui
    VERSION 1.0
    URI Main
    QML_FILES
    main.qml
    PageItem.qml
    ClientEndpoint.qml
    ClientEndpoint.js
    DeserializationWorker.js
    sharedData.js
    SharedData1.qml
    DeserializationWorker.qml
    AppLauncher.qml
    GuiPage.qml
    SystemState.qml
    RobotState.qml
    NavSubscriptions.qml
)

target_compile_definitions(xbot2_gui
    PRIVATE $<$<OR:$<CONFIG:Debug>,$<CONFIG:RelWithDebInfo>>:QT_QML_DEBUG>)

if(MSVC)
    target_compile_options(xbot2_gui PRIVATE /bigobj)
elseif(MINGW)
    target_compile_options(xbot2_gui PRIVATE "-Wa,-mbig-obj")
endif()

if(WIN32)
    configure_file(
        packaging/windows/xbot2-gui.rc.in
        ${CMAKE_CURRENT_BINARY_DIR}/xbot2-gui.rc
        @ONLY
    )
    target_sources(xbot2_gui PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/xbot2-gui.rc)
endif()

target_link_libraries(xbot2_gui
    PUBLIC
    Qt6::Core
    Qt6::Quick
    Qt6::WebSockets
    Qt6::QuickControls2
    Qt6::Widgets
    Qt6::TextToSpeech
    Qt6::Quick3D
)

if(TARGET Qt6::GamepadLegacy)

    target_link_libraries(xbot2_gui
        PUBLIC
        Qt6::GamepadLegacy
    )

    target_compile_definitions(xbot2_gui
        PRIVATE
        -DXBOT2_GUI_USE_GAMEPAD
    )

endif()

if(NOT EMSCRIPTEN)

    target_link_libraries(xbot2_gui
        PUBLIC
        Qt6::WebView
    )

endif()

if(XBOT2_GUI_WITH_WEBENGINE AND NOT EMSCRIPTEN AND NOT ANDROID)
    target_link_libraries(xbot2_gui
        PUBLIC
        Qt6::WebEngineQuick
    )
endif()


## version information
target_compile_definitions(xbot2_gui PRIVATE -DXBOT2_GUI_VERSION_MAJOR=${robot_monitoring_VERSION_MAJOR})
target_compile_definitions(xbot2_gui PRIVATE -DXBOT2_GUI_VERSION_MINOR=${robot_monitoring_VERSION_MINOR})
target_compile_definitions(xbot2_gui PRIVATE -DXBOT2_GUI_VERSION_PATCH=${robot_monitoring_VERSION_PATCH})

## add modules
add_subdirectory(Common)

add_subdirectory(Concert)

add_subdirectory(Horizon)

add_subdirectory(Font)

add_subdirectory(Ecat)

add_subdirectory(ExpandableBottomBar)

add_subdirectory(Home)

add_subdirectory(LivePlot)

add_subdirectory(Launcher)

add_subdirectory(Menu)

add_subdirectory(Monitoring)

add_subdirectory(Network)

add_subdirectory(Protobuf)

add_subdirectory(Audio)

add_subdirectory(TestThings)

add_subdirectory(Joy)

add_subdirectory(VideoMpegTs)

add_subdirectory(ViewerQuick3D)

add_subdirectory(Diagnostics)


# robot model
add_subdirectory(RobotModel/)

# deploy
if(NOT ANDROID AND NOT EMSCRIPTEN)

    set(QT_ENABLE_VERBOSE_DEPLOYMENT TRUE)

    # Install the executable into "${CMAKE_INSTALL_PREFIX}/bin".
    install(TARGETS xbot2_gui
        BUNDLE  DESTINATION .
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )

    if(UNIX AND NOT APPLE)
        # AppImage entry point and desktop integration metadata. Keeping these
        # in the install tree also makes the unpacked AppDir directly runnable.
        install(PROGRAMS packaging/AppRun DESTINATION .)
        install(FILES packaging/xbot2-gui.desktop DESTINATION .)
        install(FILES Font/icons/alberobotics.png
            DESTINATION .
            RENAME xbot2-gui.png
        )
    endif()

    # Generate the deployment script for the target MyApp.
    qt_generate_deploy_qml_app_script(
        TARGET xbot2_gui
        OUTPUT_SCRIPT deploy_script
        NO_UNSUPPORTED_PLATFORM_ERROR
    )

    # Call the deployment script on "cmake --install".
    install(SCRIPT ${deploy_script})

    if(UNIX AND NOT APPLE)
        # Linux deployment needs files not currently discovered by Qt's
        # generated deployment script.
        configure_file(
            ${CMAKE_CURRENT_SOURCE_DIR}/cmake/HackDeployMissingFiles.cmake.in
            ${CMAKE_CURRENT_BINARY_DIR}/cmake/HackDeployMissingFiles.cmake
            @ONLY
        )

        install(SCRIPT ${CMAKE_CURRENT_BINARY_DIR}/cmake/HackDeployMissingFiles.cmake)
    endif()

endif()

# Android: after the apk, a copy signed with the local debug key, which
# `adb install` accepts (the apk itself is unsigned in release builds; CI
# signs it with the release key). Off when there is no debug keystore.
if(ANDROID)
    set(XBOT2_GUI_DEBUG_KEYSTORE "$ENV{HOME}/.android/debug.keystore"
        CACHE FILEPATH "Keystore for the debug-signed apk")
    file(GLOB _build_tools LIST_DIRECTORIES true "${ANDROID_SDK_ROOT}/build-tools/*")
    list(SORT _build_tools COMPARE NATURAL ORDER DESCENDING)
    list(GET _build_tools 0 _build_tools)  # latest
    find_program(XBOT2_GUI_ZIPALIGN zipalign HINTS "${_build_tools}" NO_DEFAULT_PATH)
    find_program(XBOT2_GUI_APKSIGNER apksigner HINTS "${_build_tools}" NO_DEFAULT_PATH)

    if(EXISTS "${XBOT2_GUI_DEBUG_KEYSTORE}" AND XBOT2_GUI_ZIPALIGN AND XBOT2_GUI_APKSIGNER)
        set(_apk_dir "${CMAKE_CURRENT_BINARY_DIR}/android-build")
        add_custom_target(xbot2_gui_debugsigned_apk ALL
            COMMAND "${XBOT2_GUI_ZIPALIGN}" -f -p 4 xbot2_gui.apk xbot2_gui-aligned.apk
            COMMAND "${XBOT2_GUI_APKSIGNER}" sign --ks "${XBOT2_GUI_DEBUG_KEYSTORE}"
                    --ks-pass pass:android --ks-key-alias androiddebugkey
                    --out xbot2_gui-debugsigned.apk xbot2_gui-aligned.apk
            COMMAND "${CMAKE_COMMAND}" -E rm -f xbot2_gui-aligned.apk
            WORKING_DIRECTORY "${_apk_dir}"
            COMMENT "Signing ${_apk_dir}/xbot2_gui-debugsigned.apk with the debug key"
            VERBATIM)
        # Qt creates the apk target when it finalizes xbot2_gui
        add_dependencies(xbot2_gui_debugsigned_apk apk)
    else()
        message(STATUS "No debug keystore or build tools: no debug-signed apk")
    endif()
endif()
