import QtQuick

import "lib.js" as T

// Open the GUI settings from Home, flip a setting and check its effect,
// try a wrong admin password, close the sheet.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        T.waitItem(t, 'text~=UDP and WebSocket', 10000)

        T.clickOn(t, 'text=GUI settings')
        T.waitItem(t, 'text~=Saved on this device')
        T.shot(t, 'settings', out)

        // force websocket: the connection card says so, and back
        T.clickOn(t, 'name=Force WebSocket')
        T.waitItem(t, 'text~=WebSocket only (UDP off)', 5000)
        T.clickOn(t, 'name=Force WebSocket')
        T.waitItem(t, 'text~=UDP and WebSocket', 10000)

        // a wrong admin password keeps it locked
        T.fill(t, 'placeholderText=Password', 'not-the-password')
        T.clickOn(t, 'text=Unlock')
        T.waitItem(t, 'text=Locked')
        T.expect(t, t.find('text=Unlocked') === null, 'unlocked with a wrong password')

        T.clickOn(t, 'closeSettings')
        T.waitGone(t, 'text~=Saved on this device', 3000)
    }
}
