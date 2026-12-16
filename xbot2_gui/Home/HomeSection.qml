import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Font

// A titled block of the Home page. When collapsible, the header toggles the
// content and shows `summary` on the right while collapsed.
ColumnLayout {

    property string title
    property color titleColor: palette.text
    property string summary
    property color summaryColor: CommonProperties.colors.secondaryText
    property bool collapsible: false
    property bool collapsed: false
    default property alias content: body.data
    property alias headerItems: extra.data

    //
    id: root
    spacing: CommonProperties.geom.spacing

    MaterialSymbols {
        id: syms
    }

    RowLayout {

        Layout.fillWidth: true
        Layout.minimumHeight: root.collapsible ? 44 : 0
        spacing: 8

        Label {
            visible: root.collapsible
            text: root.collapsed ? MaterialSymbolNames.chevronRight : MaterialSymbolNames.expandMore
            font.family: syms.font.family
            font.pixelSize: 20
        }

        Label {
            text: root.title
            color: root.titleColor
            font.pixelSize: CommonProperties.font.h3
            font.weight: Font.Medium
            Layout.fillWidth: true
            elide: Text.ElideRight
        }

        Label {
            visible: root.collapsible && root.collapsed && text !== ''
            text: root.summary
            color: root.summaryColor
            font.pixelSize: 12
        }

        RowLayout {
            id: extra
            visible: !root.collapsed
        }

        TapHandler {
            enabled: root.collapsible
            onTapped: root.collapsed = !root.collapsed
        }

        HoverHandler {
            enabled: root.collapsible
            cursorShape: Qt.PointingHandCursor
        }
    }

    ColumnLayout {
        id: body
        visible: !root.collapsed
        Layout.fillWidth: true
        Layout.fillHeight: true
        spacing: CommonProperties.geom.spacing
    }
}
