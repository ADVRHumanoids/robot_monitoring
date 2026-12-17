import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common

// Joint safety and filter: a status card like Home's connection card.
// Stop/Restore toggles the joints; Filter… opens the filter settings.
OutlinedCard {

    property bool jointActive: false
    property real filterCutoff: 0.0
    property bool filterActive: true
    property bool known: false   // a joint_device_info message has arrived
    property alias filterOpen: filterBtn.checked

    signal setSafetyState(bool ok)
    signal setFilterCutoff(string profile)
    signal setFilterActive(bool ok)

    readonly property string profile: filterCutoff <= 2.0 ? 'safe' : filterCutoff <= 10.0 ? 'medium' : 'fast'

    //
    id: root
    status: !known ? 'off' : jointActive ? 'ok' : 'err'

    contentItem: ColumnLayout {

        spacing: 8

        RowLayout {
            spacing: 10
            Layout.fillWidth: true

            StatusDot {
                kind: root.status
            }

            ColumnLayout {
                spacing: 0
                Layout.fillWidth: true
                Label {
                    text: !root.known ? 'Joint safety' : root.jointActive ? 'Operational' : 'Safe'
                    font.pixelSize: CommonProperties.font.h3
                    elide: Text.ElideRight
                    Layout.fillWidth: true
                }
                Label {
                    text: !root.known ? 'Waiting for the robot'
                          : (root.jointActive ? 'Joints enabled' : 'Joints disabled')
                            + ' · ' + (root.filterActive ? `filter ${root.profile}, ${root.filterCutoff} Hz` : 'filter off')
                    font.pixelSize: 12
                    color: CommonProperties.colors.secondaryText
                    elide: Text.ElideRight
                    Layout.fillWidth: true
                }
            }
        }

        RowLayout {
            spacing: 8
            Button {
                text: root.jointActive ? 'Stop' : 'Restore'
                enabled: root.known
                onClicked: root.setSafetyState(!root.jointActive)
            }
            Button {
                id: filterBtn
                text: 'Filter…'
                checkable: true
                enabled: root.known
            }
        }

        // filter settings
        ColumnLayout {
            visible: filterBtn.checked
            enabled: root.jointActive
            spacing: 4
            Layout.fillWidth: true

            Switch {
                text: 'Filter'
                checked: root.filterActive
                onToggled: {
                    root.setFilterActive(checked)
                    // follow what the robot reports, not the click
                    checked = Qt.binding(() => root.filterActive)
                }
            }

            RowLayout {
                spacing: 6
                enabled: root.filterActive
                Repeater {
                    model: [['safe', 'Safe'], ['medium', 'Medium'], ['fast', 'Fast']]
                    Button {
                        required property var modelData
                        text: modelData[1]
                        // not checkable: a click must not break the binding
                        // to the profile the robot reports
                        highlighted: root.profile === modelData[0]
                        onClicked: root.setFilterCutoff(modelData[0])
                    }
                }
            }
        }
    }
}
