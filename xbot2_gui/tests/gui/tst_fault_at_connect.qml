import QtQuick

import Common

import "lib.js" as T

// A joint fault already active when the GUI connects is notified and listed
// under Home's Problems, like one raised while connected; the row opens
// Monitoring on the faulty joint, and the row goes once the fault clears.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        const store = CommonProperties.notifications

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const client = t.window().items.home.client
        T.waitFor(t, () => client.isFinalized, 15000, 'joint info')

        const posted = prefix => {
            for(let i = 0; i < store.entries.count; i++) {
                if(store.entries.get(i).text.startsWith(prefix)) return true
            }
            return false
        }
        const fault = on => client.doRequestAsync('POST', `/mock/fault?on=${on ? 1 : 0}`, '', true)
        const active = () => client.robot.faultStates['joint_1']?.active === true

        try {
            // the fault is raised, then the GUI connects again: to it, the
            // fault was there from the start
            fault(true)
            T.waitFor(t, active, 5000, 'joint_1 fault active')
            client.disconnectFromServer()
            T.waitFor(t, () => !client.isConnected, 5000, 'disconnected')
            store.clear()
            client.connectTo(client.hostname, client.port)
            T.waitItem(t, 'text~=Connected to', 15000)
            T.waitFor(t, active, 10000, 'joint_1 fault active after connecting')

            T.waitFor(t, () => posted('fault mock_overtemperature on joint_1'), 5000,
                      'the fault active at connection notified')
            const row = T.waitItem(t, 'text=fault mock_overtemperature', 5000)
            T.shot(t, 'problems', out)

            // the row opens Monitoring with the joint selected
            T.clickOn(t, 'text=fault mock_overtemperature')
            const details = T.waitItem(t, 'jointName~=joint_', 15000)
            T.waitFor(t, () => details.jointName === 'joint_1', 5000, 'joint_1 selected')

            fault(false)
            T.waitFor(t, () => !active(), 5000, 'joint_1 fault cleared')
            T.clickOn(t, 'text=Home')
            T.waitGone(t, 'text=fault mock_overtemperature', 5000)
        } finally {
            // never leave the mock faulted: it freezes the simulated motion
            fault(false)
            t.wait(500)
        }
    }
}
