import QtQuick
import QtQuick.Layouts
import QtQuick.Controls

import Common
import Main

// Home page: connect to a server, then an overview of the connection,
// the robot and the link.
Item {

    property ClientEndpoint client

    // warnings and errors since the page was last shown (badge in the navigation)
    property int numErrors: 0

    signal restartUi()

    function openSettings() {
        configPopup.open()
    }

    //
    id: root

    // "Change server" keeps the connection until another server answers
    property bool changingServer: false
    readonly property bool showConnect: !client.isConnected || changingServer
    // two panes side by side, else one scrolling column
    readonly property bool wide: width >= 900

    LinkStats {
        id: stats
        client: root.client
    }

    Connections {
        target: root.client
        function onIsConnectedChanged() {
            if(root.client.isConnected) root.changingServer = false
        }
    }

    Connections {

        target: CommonProperties.notifications

        function onNewInfo(txt, name) {
            overview.log.addMsg(txt, name)
        }

        function onNewWarning(txt, name) {
            overview.log.addMsg(txt, name, 1)
            root.numErrors += 1
        }

        function onNewError(txt, name) {
            overview.log.addMsg(txt, name, 2)
            root.numErrors += 1
        }
    }

    ConnectView {
        anchors.fill: parent
        visible: root.showConnect
        client: root.client
        changingServer: root.changingServer
        onSettingsRequested: configPopup.open()
        onCancelRequested: root.changingServer = false
    }

    ColumnLayout {

        anchors.fill: parent
        visible: !root.showConnect
        spacing: 16

        // header
        RowLayout {
            Layout.fillWidth: true
            spacing: 12

            Label {
                text: 'Home'
                font.pixelSize: 22
                font.weight: Font.Medium
            }

            Label {
                text: `xbot2 GUI ${appData.version.join('.')}`
                font.pixelSize: 12
                color: CommonProperties.colors.secondaryText
                Layout.fillWidth: true
                elide: Text.ElideRight
            }

            GuiSettingsButton {
                onClicked: configPopup.open()
            }
        }

        ScrollView {

            id: scroll
            Layout.fillWidth: true
            Layout.fillHeight: true
            contentWidth: availableWidth

            GridLayout {

                width: scroll.availableWidth
                height: root.wide ? Math.max(implicitHeight, scroll.availableHeight) : implicitHeight
                columns: root.wide ? 2 : 1
                uniformCellWidths: root.wide
                columnSpacing: CommonProperties.geom.margins
                rowSpacing: 20

                Pane {
                    Layout.fillWidth: true
                    Layout.fillHeight: root.wide
                    Layout.alignment: Qt.AlignTop
                    padding: root.wide ? 16 : 0
                    background: Rectangle {
                        visible: root.wide
                        radius: 12
                        color: Qt.lighter(root.palette.window)
                    }

                    OverviewPane {
                        id: overview
                        anchors.fill: parent
                        client: root.client
                        stats: stats
                        compact: !root.wide
                        onChangeServerRequested: root.changingServer = true
                    }
                }

                Pane {
                    Layout.fillWidth: true
                    Layout.fillHeight: root.wide
                    Layout.alignment: Qt.AlignTop
                    padding: root.wide ? 16 : 0
                    background: Rectangle {
                        visible: root.wide
                        radius: 12
                        color: Qt.lighter(root.palette.window)
                    }

                    DetailsPane {
                        anchors.fill: parent
                        client: root.client
                        stats: stats
                        compact: !root.wide
                    }
                }
            }
        }
    }

    Drawer {
        id: configPopup
        edge: Qt.BottomEdge

        width: parent.width
        height: parent.height * 0.9
        interactive: true
        background: Rectangle {
            color: Qt.lighter(root.palette.window, 1.25)
            radius: 16
            Rectangle {
                // square off the bottom corners
                anchors { left: parent.left; right: parent.right; bottom: parent.bottom }
                height: 16
                color: parent.color
            }
        }
        Configuration {
            client: root.client
            anchors.fill: parent
            onClosed: configPopup.close()
        }
        modal: true
        focus: true
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
        padding: 16
        leftPadding: root.wide ? 32 : 16
        rightPadding: root.wide ? 32 : 16
        clip: true
    }
}
