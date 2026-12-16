import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Font

// Opens the GUI settings. Icon only on narrow screens.
Button {

    property bool iconOnly: CommonProperties.geom.compactLayout

    //
    id: root

    flat: iconOnly
    Accessible.name: 'GUI settings'
    ToolTip.visible: iconOnly && hovered
    ToolTip.text: 'GUI settings'

    MaterialSymbols {
        id: syms
    }

    contentItem: RowLayout {
        spacing: 8
        Label {
            text: MaterialSymbolNames.settings
            font.family: syms.font.family
            font.pixelSize: 20
            color: root.palette.buttonText
            Layout.alignment: Qt.AlignVCenter
        }
        Label {
            visible: !root.iconOnly
            text: 'GUI settings'
            font: root.font
            color: root.palette.buttonText
            Layout.alignment: Qt.AlignVCenter
        }
    }
}
