import QtQuick

import "lib.js" as T

// Jog card: a goal set for one joint is kept when another joint is selected,
// comes back when that joint is selected again, and all goals go in one send.
QtObject {

    function goal(t, value) {
        T.fill(t, 'jogValue', value)
        t.key(0x01000004 /* Key_Return */)
        t.wait(200)
    }

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        T.clickOn(t, 'text=Monitoring')
        T.waitItem(t, 'jointBar_joint_5', 15000)
        T.waitFor(t, () => t.find('text=Operational') !== null, 10000, 'joints enabled')

        for (const l of t.findAll('text=Dismiss')) {
            let b = l
            while (b && typeof b.clicked !== 'function') b = b.parent
            if (b) b.clicked()
        }

        const card = t.find('name=Joint Command')
        card.collapsed = false
        t.wait(500)
        const slider = t.find('jogSlider')

        // goals away from where the joints are now, so reaching them proves the send
        const away = name => t.find('jointBar_' + name).value > 0 ? -0.4 : 0.4
        const g2 = away('joint_2'), g5 = away('joint_5') * 0.75

        // a goal for joint_2
        T.clickOn(t, 'jointBar_joint_2')
        T.waitFor(t, () => card.ctrlJoints.join() === 'joint_2', 3000, 'joint_2 selected')
        goal(t, String(g2))
        T.expect(t, Math.abs(slider.value - g2) < 1e-6, `slider at ${g2}, got ${slider.value}`)

        // selecting joint_5 keeps it
        T.clickOn(t, 'jointBar_joint_5')
        T.waitItem(t, 'savedGoal_joint_2', 3000)
        T.expect(t, Math.abs(card.savedGoals['joint_2'] - g2) < 1e-6, 'joint_2 goal saved')

        // back to joint_2: its goal returns to the slider, then joint_5 again
        T.clickOn(t, 'jointBar_joint_2')
        T.waitFor(t, () => Math.abs(slider.value - g2) < 1e-6, 3000, 'joint_2 goal back on the slider')
        T.waitGone(t, 'savedGoal_joint_2', 3000)
        T.clickOn(t, 'jointBar_joint_5')
        T.waitItem(t, 'savedGoal_joint_2', 3000)
        goal(t, String(g5))

        T.waitItem(t, 'text~=Send 2 goals', 3000)
        T.shot(t, 'jog-goals', out)

        // one send for both; goals clear once the trajectory is done
        T.expect(t, Math.abs(t.find('jointBar_joint_2').value - g2) > 0.3, 'joint_2 already at its goal')
        T.clickOn(t, 'text~=Send 2 goals')
        T.waitGone(t, 'savedGoal_joint_2', 15000)
        T.waitFor(t, () => {
            const bars = t.find('jointBar_joint_2'), bars5 = t.find('jointBar_joint_5')
            return Math.abs(bars.value - g2) < 0.05 && Math.abs(bars5.value - g5) < 0.05
        }, 8000, 'both joints at their goals')
        T.shot(t, 'jog-sent', out)
    }
}
