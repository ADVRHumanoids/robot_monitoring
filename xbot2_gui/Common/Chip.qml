import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import Font

// A small rounded toggle, as for filters and options. Checked chips are
// tinted with the accent color. dropDown adds an arrow, for a chip that
// opens a menu.
AbstractButton {

    property color accent: Material.accent
    property bool dropDown: false

    //
    id: root

    checkable: true
    implicitHeight: 32
    implicitWidth: content.implicitWidth + 2 * 14
    hoverEnabled: true
    focusPolicy: Qt.StrongFocus

    contentItem: Item {
        id: content
        implicitWidth: row.implicitWidth
        implicitHeight: row.implicitHeight
        opacity: root.enabled ? 1 : 0.5

        Row {
            id: row
            anchors.centerIn: parent
            spacing: 2

            Label {
                id: label
                text: root.text
                font.pixelSize: 13
                anchors.verticalCenter: parent.verticalCenter
                color: root.checked ? root.accent : root.palette.text
            }

            // a symbol of the bundled font: arrows such as U+25BE are
            // missing from Android's fonts
            Label {
                visible: root.dropDown
                text: MaterialSymbolNames.expandMore
                font.family: MaterialSymbolNames.emptyFont.font.family
                font.pixelSize: 18
                anchors.verticalCenter: parent.verticalCenter
                color: label.color
            }
        }
    }

    background: Rectangle {
        radius: height / 2
        color: root.checked ? Qt.alpha(root.accent, 0.16)
                            : root.hovered ? Qt.alpha(root.palette.text, 0.06) : 'transparent'
        border.width: root.visualFocus ? 2 : 1
        border.color: root.checked ? Qt.alpha(root.accent, 0.6) : Qt.alpha(root.palette.text, 0.3)
    }
}
