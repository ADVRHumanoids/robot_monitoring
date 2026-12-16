import QtQuick

import "lib.js" as T

// Home's Problems section and the Process tab badge follow client.system.
// Made-up processes are added to it, since the mock's own statuses arrive
// several times a second and would overwrite edited real ones.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)

        // the process list and plugin states arrive
        const client = T.waitFor(t, () => t.window().items?.home?.client, 5000, 'Home page client')
        const system = client.system
        T.waitFor(t, () => Object.keys(system.processes).length > 0, 10000, 'process list')
        T.waitItem(t, 'text~=plugins, ', 10000)

        const processButton = () => t.find('text=Process')
        const baseline = system.problemCount
        T.expect(t, processButton().badgeNum === baseline,
                 `Process badge ${processButton().badgeNum}, expected ${baseline}`)

        // a failed process and a machine not answering
        system.processes = Object.assign({}, system.processes, {
            test_failed: {status: 'Killed', machine: 'local', visible: true},
            test_far_a: {status: 'unknown', machine: 'test@nowhere', visible: true},
            test_far_b: {status: 'unknown', machine: 'test@nowhere', visible: true}
        })

        T.waitItem(t, 'text=Problems')
        T.waitItem(t, 'text=test_failed failed')
        T.waitItem(t, 'text=test@nowhere not answering')
        T.waitItem(t, 'text~=test_far_a, test_far_b unreachable')
        T.expect(t, processButton().badgeNum === baseline + 2,
                 `Process badge ${processButton().badgeNum}, expected ${baseline + 2}`)
        T.shot(t, 'problems', out)

        // a row opens the Process tab
        T.clickOn(t, 'text=test_failed failed')
        T.waitGone(t, 'text=Latest notifications')
        T.expect(t, processButton().badgeNum === baseline + 2, 'opening Process cleared its badge')

        // fixed: the badge goes back
        let fixed = Object.assign({}, system.processes)
        delete fixed.test_failed
        delete fixed.test_far_a
        delete fixed.test_far_b
        system.processes = fixed
        T.waitFor(t, () => processButton().badgeNum === baseline, 2000, 'badge back to the baseline')
    }
}
