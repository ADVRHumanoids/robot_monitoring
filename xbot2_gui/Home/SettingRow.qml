import QtQuick
import QtQuick.Layouts
import QtQuick.Controls

import Common

// One setting: title and description on the left, a control on the right.
ColumnLayout {
    id: settingRow
    property string title
    property string description
    default property alias control: controlSlot.data
    Layout.fillWidth: true
    spacing: 0
    Rectangle {
        Layout.fillWidth: true
        Layout.preferredHeight: 1
        color: Qt.rgba(1, 1, 1, 0.06)
    }
    RowLayout {
        Layout.fillWidth: true
        Layout.margins: 14
        Layout.topMargin: 10
        Layout.bottomMargin: 10
        spacing: 16
        ColumnLayout {
            spacing: 2
            Layout.fillWidth: true
            Label {
                text: settingRow.title
                visible: text !== ''
                Layout.fillWidth: true
                wrapMode: Text.Wrap
            }
            Label {
                text: settingRow.description
                visible: text !== ''
                font.pixelSize: 12
                color: CommonProperties.colors.secondaryText
                Layout.fillWidth: true
                wrapMode: Text.Wrap
            }
        }
        RowLayout {
            id: controlSlot
            Layout.alignment: Qt.AlignVCenter
        }
    }
}
