qt_add_library(xbot2_gui_home STATIC)

qt_add_qml_module(xbot2_gui_home
    URI Home
    VERSION 1.0
    QML_FILES
    HelloScreen.qml
    ConnectView.qml
    OverviewPane.qml
    DetailsPane.qml
    HomeSection.qml
    GuiSettingsButton.qml
    LinkStats.qml
    Configuration.qml
    ConfigurationAudio.qml
    SettingsCard.qml
    SettingRow.qml
)

target_link_libraries(xbot2_gui PRIVATE xbot2_gui_homeplugin)
