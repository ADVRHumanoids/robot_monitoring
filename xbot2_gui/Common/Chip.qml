import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material

// A small rounded toggle, as for filters and options. Checked chips are
// tinted with the accent color.
AbstractButton {

    property color accent: Material.accent

    //
    id: root

    checkable: true
    implicitHeight: 32
    implicitWidth: label.implicitWidth + 2 * 14
    hoverEnabled: true
    focusPolicy: Qt.StrongFocus

    contentItem: Label {
        id: label
        text: root.text
        font.pixelSize: 13
        horizontalAlignment: Text.AlignHCenter
        verticalAlignment: Text.AlignVCenter
        color: root.checked ? root.accent : root.palette.text
        opacity: root.enabled ? 1 : 0.5
    }

    background: Rectangle {
        radius: height / 2
        color: root.checked ? Qt.alpha(root.accent, 0.16)
                            : root.hovered ? Qt.alpha(root.palette.text, 0.06) : 'transparent'
        border.width: root.visualFocus ? 2 : 1
        border.color: root.checked ? Qt.alpha(root.accent, 0.6) : Qt.alpha(root.palette.text, 0.3)
    }
}
