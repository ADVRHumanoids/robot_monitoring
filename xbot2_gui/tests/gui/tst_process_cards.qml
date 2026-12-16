import QtQuick

import "lib.js" as T

// Cards in the Process tab: a collapsed plugin card shows only its header
// (its Start/Stop, Abort and CPU bar used to draw below the card), expanding
// shows them, and flipping a card to its settings and back still works.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        T.clickOn(t, 'text=Process')
        const homing = T.waitItem(t, 'pluginName=homing', 10000)
        t.wait(500)

        // all plugin cards start collapsed
        T.expect(t, t.find('text=Abort') === null, 'Abort shown while plugin cards are collapsed')
        T.shot(t, 'collapsed', out)

        // expand one: its buttons appear, inside the card
        const chevron = T.findWithin(homing, c => c.text === '')
        T.expect(t, chevron !== null, 'no expand button on the homing card')
        t.click(chevron)
        const abort = T.waitItem(t, 'text=Abort')
        t.wait(500)  // height animation
        const a = abort.mapToItem(homing, 0, 0)
        T.expect(t, a.y >= 0 && a.y + abort.height <= homing.height + 1,
                 `Abort (y ${a.y}) outside the homing card (height ${homing.height})`)
        T.shot(t, 'expanded', out)

        // collapse again
        t.click(T.findWithin(homing, c => c.text === ''))
        T.waitGone(t, 'text=Abort')

        // flip a card to its settings, then cancel
        const gear = T.waitItem(t, 'text=')
        t.click(gear)
        T.waitItem(t, 'text=Cancel')
        t.wait(700)  // flip animation
        T.expect(t, t.findAll('flipped=true').length === 1, 'no card flipped after the gear')
        T.clickOn(t, 'text=Cancel')
        T.waitFor(t, () => t.findAll('flipped=true').length === 0, 2000, 'card to flip back')
    }
}
