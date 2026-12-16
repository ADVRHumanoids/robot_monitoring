import QtQuick

import "lib.js" as T

// Start with no server at the configured address (run.sh points it at a
// closed port), check the error and retry state, then connect to the mock.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        const mockPort = Qt.application.arguments.find(a => a.startsWith('mock:'))?.slice(5) ?? '18080'

        T.setWindowSize(t, 1440, 960)

        T.waitItem(t, 'text=Connect to a robot')
        T.waitItem(t, 'text=Not connected', 10000)
        T.waitItem(t, 'text~=Connection refused', 10000)
        T.waitItem(t, 'text~=Trying again · attempt')
        T.shot(t, 'disconnected', out)

        // stop retrying
        T.clickOn(t, 'text=Stop trying')
        T.waitItem(t, 'text~=Stopped trying')
        T.expect(t, t.find('text=Stop trying') === null, '"Stop trying" still shown after stopping')

        // connect to the mock server by typing its port
        T.fill(t, 'placeholderText=Port', mockPort)
        T.clickOn(t, 'text=Connect')
        T.waitItem(t, 'text~=Connected to 127.0.0.1:' + mockPort, 15000)
        T.waitItem(t, 'text=Home')
        T.shot(t, 'connected-after-typing', out)
    }
}
