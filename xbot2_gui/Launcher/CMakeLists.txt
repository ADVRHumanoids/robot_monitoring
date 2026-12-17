add_library(xbot2_gui_launcher STATIC)

qt_add_qml_module(xbot2_gui_launcher
    URI Launcher
    VERSION 1.0
    QML_FILES
    Launcher.js
    Launcher.qml
    CustoCommand.qml
    Dashboard.qml
    Dashboard.js
    DashboardStatus.qml
    QML_FILES SearchBox.qml
    QML_FILES Status.js
    QML_FILES ProcessRow.qml
    QML_FILES PluginRow.qml
    QML_FILES ProcessPanel.qml
    QML_FILES StartOptions.qml
    QML_FILES ConsolePane.qml
    QML_FILES Reveal.qml
    QML_FILES SectionedList.qml
)

target_link_libraries(xbot2_gui PRIVATE xbot2_gui_launcherplugin)
