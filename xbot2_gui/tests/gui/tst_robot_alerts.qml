import QtQuick

import Common

import "lib.js" as T

// Robot alerts reach every page: with the Monitoring page never opened, a
// joint fault raised and cleared on the mock robot is notified, and the
// battery limit comes from the server (the mock's 48 V is not low).
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        const store = CommonProperties.notifications

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const client = t.window().items.home.client
        T.waitFor(t, () => client.isFinalized, 15000, 'joint info')
        T.expect(t, t.find('objectName~=jointBar_') === null, 'Monitoring page loaded')

        // the server's limit, below the mock's steady 48 V: no battery alert
        T.expect(t, client.robot.batteryLowVoltage === 46,
                 `battery limit ${client.robot.batteryLowVoltage}, expected the mock's 46`)

        const posted = prefix => {
            for(let i = 0; i < store.entries.count; i++) {
                if(store.entries.get(i).text.startsWith(prefix)) return true
            }
            return false
        }
        const fault = on => client.doRequestAsync('POST', `/mock/fault?on=${on ? 1 : 0}`, '', true)

        T.waitFor(t, () => Object.keys(client.robot.faultStates).length > 0, 5000, 'fault state')
        store.clear()
        try {
            fault(true)
            T.waitFor(t, () => posted('fault mock_overtemperature on joint_1'), 5000, 'fault notified')
            T.expect(t, client.robot.faultStates['joint_1'].active, 'joint_1 fault not active')
            T.shot(t, 'fault', out)

            fault(false)
            T.waitFor(t, () => posted('fault mock_overtemperature cleared on joint_1'), 5000, 'clear notified')
            T.expect(t, !client.robot.faultStates['joint_1'].active, 'joint_1 fault still active')
        } finally {
            // never leave the mock faulted: it freezes the simulated motion
            fault(false)
            t.wait(500)
        }

        T.expect(t, !posted('battery voltage'), 'battery notified below the limit')
        T.expect(t, t.find('objectName~=jointBar_') === null, 'Monitoring page loaded')
    }
}
