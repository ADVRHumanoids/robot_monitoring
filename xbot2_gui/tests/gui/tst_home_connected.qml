import QtQuick

import "lib.js" as T

// Start connected to the mock server and exercise the connected Home.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)

        // figures arrive within a couple of sampling periods
        T.waitItem(t, 'text=Link')
        T.waitItem(t, 'text~=xbot2-gui-server', 10000)
        T.waitFor(t, () => t.findAll('text~=kbit/s').length > 2, 10000, 'stream rates')

        // streams: totals switch changes the column
        T.waitItem(t, 'text=Messages/s')
        T.clickOn(t, 'text=Totals')
        T.waitItem(t, 'text=Messages')
        T.clickOn(t, 'text=Totals')
        T.waitItem(t, 'text=Messages/s')

        // restart asks first; cancel keeps the connection
        T.clickOn(t, 'text=Restart server…')
        T.waitItem(t, 'text=Restart the server?')
        T.shot(t, 'restart-dialog', out)
        T.clickOn(t, 'text=Cancel')
        T.waitGone(t, 'text=Restart the server?')
        T.expect(t, t.find('text~=Connected to') !== null, 'connection lost after cancelling restart')

        // change server, then cancel
        T.clickOn(t, 'text=Change server')
        T.waitItem(t, 'text=Cancel')
        T.waitItem(t, 'text~=Recent servers')
        T.shot(t, 'change-server', out)
        T.clickOn(t, 'text=Cancel')
        T.waitItem(t, 'text=Home')

        // disconnect stops retrying; connect again
        T.clickOn(t, 'text=Disconnect')
        T.waitItem(t, 'text~=Stopped trying', 5000)
        T.clickOn(t, 'text=Connect')
        T.waitItem(t, 'text~=Connected to', 15000)
    }
}
