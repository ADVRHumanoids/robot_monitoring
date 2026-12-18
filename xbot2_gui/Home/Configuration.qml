import QtQuick
import QtQuick.Layouts
import QtQuick.Controls

import Common
import Font
import Joy
import Main

// GUI settings, shown as a bottom sheet from the Home page.
// Everything here is stored on this device only.
ColumnLayout {

    property ClientEndpoint client

    signal closed()

    //
    id: root
    spacing: 16

    // two columns of cards on wide windows
    readonly property bool wide: width >= 760

    MaterialSymbols {
        id: syms
    }

    component SettingSwitch: Switch {
        property string name
        Accessible.name: name
        padding: 0
    }

    // header
    RowLayout {
        Layout.fillWidth: true
        spacing: 12

        Label {
            text: 'GUI settings'
            font.pixelSize: 22
            font.weight: Font.Medium
        }

        Label {
            text: `Saved on this device · xbot2 GUI ${appData.version.join('.')}`
            font.pixelSize: 12
            color: CommonProperties.colors.secondaryText
            Layout.fillWidth: true
            elide: Text.ElideRight
        }

        ToolButton {
            text: MaterialSymbolNames.close
            font.family: syms.font.family
            font.pixelSize: 20
            objectName: 'closeSettings'
            Accessible.name: 'Close settings'
            onClicked: root.closed()
        }
    }

    ScrollView {

        id: scroll
        Layout.fillWidth: true
        Layout.fillHeight: true
        contentWidth: availableWidth

        GridLayout {

            width: scroll.availableWidth
            columns: root.wide ? 2 : 1
            uniformCellWidths: root.wide
            columnSpacing: 16
            rowSpacing: 16

            // left column
            ColumnLayout {
                Layout.fillWidth: true
                Layout.alignment: Qt.AlignTop
                spacing: 16

                SettingsCard {
                    title: 'Connection'

                    SettingRow {
                        title: 'Force WebSocket'
                        description: 'Turns off UDP and sends everything over WebSocket. Use it when the network blocks UDP.'
                        SettingSwitch {
                            name: 'Force WebSocket'
                            checked: root.client.forceWebsocket
                            onClicked: root.client.forceWebsocket = checked
                        }
                    }
                }

                SettingsCard {
                    title: 'Layout'

                    SettingRow {
                        title: 'Follow device orientation'
                        description: 'Portrait uses the phone layout and landscape the wide one. When off, the window width decides.'
                        SettingSwitch {
                            name: 'Follow device orientation'
                            checked: layout.orientationBasedLayout
                            onClicked: layout.orientationBasedLayout = checked
                        }
                    }

                    SettingRow {
                        title: 'Soft emergency stop'
                        description: 'A stop button that stays visible over every tab.'
                        SettingSwitch {
                            name: 'Soft emergency stop'
                            checked: CommonProperties.config.showSoftEmergency
                            onClicked: CommonProperties.config.showSoftEmergency = checked
                        }
                    }

                    SettingRow {
                        title: 'Monitoring widget'
                        description: 'A floating joint summary over every tab.'
                        SettingSwitch {
                            name: 'Monitoring widget'
                            checked: CommonProperties.config.showMonWidget
                            onClicked: CommonProperties.config.showMonWidget = checked
                        }
                    }
                }

                SettingsCard {
                    title: 'Notifications'

                    SettingRow {
                        title: 'Pop-ups'
                        description: 'Warnings and errors pop up at the bottom of the window. When off, they are only listed under the bell.'
                        SettingSwitch {
                            name: 'Notification pop-ups'
                            checked: CommonProperties.config.showNotificationPopups
                            onClicked: CommonProperties.config.showNotificationPopups = checked
                        }
                    }
                }

                SettingsCard {
                    title: 'Process tab'

                    SettingRow {
                        title: 'Operation mode bar'
                        description: 'The operation mode controls above the process list.'
                        SettingSwitch {
                            name: 'Operation mode bar'
                            checked: CommonProperties.config.showLauncherDashboard
                            onClicked: CommonProperties.config.showLauncherDashboard = checked
                        }
                    }
                }
            }

            // right column
            ColumnLayout {
                Layout.fillWidth: true
                Layout.alignment: Qt.AlignTop
                spacing: 16

                SettingsCard {
                    title: 'Gamepad'
                    visible: appData.hasGamepadCapability

                    SettingRow {
                        description: gamepad.connected ? 'Press buttons and move the sticks to test them.'
                                                       : 'No gamepad detected. Connect one to test it here.'
                    }

                    GamepadTest {
                        visible: gamepad.connected
                        enabled: gamepad.connected
                        Layout.fillWidth: true
                        Layout.margins: 14
                        Layout.topMargin: 0
                    }
                }

                SettingsCard {
                    title: 'Audio'

                    ConfigurationAudio {
                        Layout.fillWidth: true
                    }
                }

                SettingsCard {
                    title: 'Admin'

                    SettingRow {
                        title: CommonProperties.config.adminPwdOk ? 'Unlocked' : 'Locked'
                        description: 'Unlocking allows writing EtherCAT parameters (Write mode in the EtherCAT tab).'
                    }

                    SettingRow {
                        visible: !CommonProperties.config.adminPwdOk

                        TextField {
                            id: pwdText
                            echoMode: TextInput.Password
                            placeholderText: 'Password'
                            Accessible.name: 'Admin password'
                            Layout.preferredWidth: 220
                            onAccepted: unlockButton.clicked()
                        }

                        Button {
                            id: unlockButton
                            text: 'Unlock'
                            onClicked: {
                                // checked here in the GUI: this hides a control, it is not access control
                                const sha256 = appData.cryptoHash(pwdText.text)
                                const expectedHash = 'iDI7Myu5OI1tJl3y5HnfHLg1PGr84DHamGBx6dEYbaA='
                                if(sha256 !== expectedHash) {
                                    CommonProperties.notifications.error('Password is not correct')
                                    return
                                }
                                pwdText.text = ''
                                CommonProperties.config.adminPwdOk = true
                                CommonProperties.notifications.info('Password correct')
                            }
                        }
                    }

                    SettingRow {
                        visible: CommonProperties.config.adminPwdOk

                        Button {
                            text: 'Lock'
                            onClicked: CommonProperties.config.adminPwdOk = false
                        }
                    }
                }
            }
        }
    }
}
