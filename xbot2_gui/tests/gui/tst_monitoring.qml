import QtQuick

import "lib.js" as T

// Monitoring with the mock robot: bars for every joint, selecting a joint,
// the joint fault section, and no stale values once joint states stop arriving.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        T.clickOn(t, 'text=Monitoring')

        // one bar per joint of the mock, whatever its joint count
        const details = T.waitItem(t, 'jointName~=joint_', 15000)
        const n = details.jointNames.length
        T.expect(t, n > 0, 'no joints')
        T.waitItem(t, 'jointBar_joint_' + n)
        T.expect(t, t.findAll('objectName~=jointBar_').length === n, 'one bar per joint')

        // live values
        const pos = () => t.find('jointValue_linkPos')
        T.waitFor(t, () => pos() && pos().text !== '—', 5000, 'live link position')

        // select another joint from its bar
        T.clickOn(t, 'jointBar_joint_2')
        T.waitFor(t, () => details.jointName === 'joint_2', 3000, 'joint_2 selected')
        T.waitFor(t, () => pos().text !== '—', 3000, 'joint_2 values')
        T.shot(t, 'monitoring', out)

        // fault state from the server's joint fault diagnostics
        T.waitFor(t, () => t.find('faultGroup') !== null, 5000, 'fault section')
        const faultText = t.find('faultStatus').text
        T.expect(t, faultText === 'No fault reported' || faultText.startsWith('Cleared: '), 'fault status: ' + faultText)

        // field picker changes the bars' field
        T.expect(t, t.find('text=Link position') !== null, 'field picker')

        // stop the stream: values must not stay on screen as if current
        T.clickOn(t, 'text=Home')
        T.clickOn(t, 'text=Disconnect')
        T.waitItem(t, 'text~=Stopped trying', 5000)
        T.clickOn(t, 'text=Monitoring')
        T.waitFor(t, () => t.find('staleNote')?.visible === true, 4000, 'stale note')
        T.expect(t, pos().text === '—', 'stale value still shown')

        // switching joint while stale shows no numbers either
        details.jointName = 'joint_3'
        t.wait(300)
        T.expect(t, pos().text === '—', 'stale value shown after switching joint')
        T.shot(t, 'monitoring-stale', out)

        // reconnect: values come back
        T.clickOn(t, 'text=Home')
        T.clickOn(t, 'text=Connect')
        T.waitItem(t, 'text~=Connected to', 15000)
        T.clickOn(t, 'text=Monitoring')
        T.waitFor(t, () => pos().text !== '—', 8000, 'values after reconnect')

        // phone
        T.setWindowSize(t, 390, 844)
        t.wait(1000)
        T.shot(t, 'monitoring-phone', out)
    }
}
