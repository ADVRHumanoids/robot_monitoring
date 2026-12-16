qt_add_library(xbot2_gui_common STATIC)

set_source_files_properties(CommonProperties.qml PROPERTIES
    QT_QML_SINGLETON_TYPE TRUE
)

set_source_files_properties(RecursiveSplitView.js PROPERTIES
    QT_QML_SKIP_QMLDIR_ENTRY TRUE
)

qt_add_qml_module(xbot2_gui_common
    URI Common
    VERSION 1.0
    QML_FILES
    AspectRatio.qml
    Card.qml
    Card1.qml
    CommonProperties.qml
    DebugRectangle.qml
    DoubleSpinBox.qml
    LabeledProgressBar.qml
    MaterialResponsiveGrid.qml
    MultiColumnLayout.qml
    MultiColumnPage.qml
    MultiMouseArea.qml
    SectionHeader.qml
    SmallToolButton.qml
    MultiPaneResponsiveLayout.qml
    LayoutClassHelper.qml
    CheckList.qml
    CheckListItem.qml
    NotificationPopup.qml
    ResizableRectangle.qml
    DelayButtonRound.qml
    DoubleSpinBox1.qml
    MultiColumnLayout1.qml
    LoadingPage.qml
    RecursiveSplitView.qml
    RecursiveSplitView.js
    QML_FILES ExpandableControl.qml
    QML_FILES FramedControl.qml
    QML_FILES FramedValue.qml
    QML_FILES TokenInput.qml
    QML_FILES StatusDot.qml
    QML_FILES OutlinedCard.qml
    QML_FILES NotificationStore.qml
    QML_FILES NotificationsPanel.qml
    QML_FILES CollapsibleSection.qml
    QML_FILES Chip.qml
)

target_link_libraries(xbot2_gui PRIVATE
    xbot2_gui_common
    xbot2_gui_commonplugin)

