import QtQuick
import QtQuick.Controls

import "lib.js" as T

// The console keeps the newest line in view, stays where it is once
// scrolled by hand, and offers "Show new output" to go back to following.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        T.clickOn(t, 'text=Process')
        const pane = T.waitItem(t, 'consolePane', 10000)
        const list = t.find('consoleLines')
        const bar = list.ScrollBar.vertical
        const button = () => t.find('text=Show new output')

        // only this test's lines, some of them wrapped
        pane.selectionRequested(['p'])
        let n = 0
        const print = count => {
            for(let i = 0; i < count; i++, n++) pane.append('p', `line ${n} ` + 'word '.repeat(n % 7 ? 1 : 80), false)
        }
        const fromEnd = () => list.originY + list.contentHeight - list.height - list.contentY
        const expectFollowing = when => {
            T.waitFor(t, () => {
                const last = list.itemAtIndex(list.count - 1)
                return pane.follow && last && Math.abs(fromEnd()) < 2
                       && last.text.startsWith(`line ${n - 1} `)
            }, 2000, `the last line in view ${when} (${fromEnd()} px from the end, follow ${pane.follow})`)
            T.expect(t, !button(), `"Show new output" shown while following, ${when}`)
        }
        // the line at the top of the view stays, and the button is offered
        const expectStays = when => {
            t.wait(600)  // the wheel's movement ends
            const top = () => list.itemAt(10, list.contentY + 30)
            const text = top().text, y = top().y - list.contentY
            for(let i = 0; i < 4; i++) {
                print(5)
                t.wait(60)
            }
            T.expect(t, top().text === text && Math.abs(top().y - list.contentY - y) < 2, `view moved ${when}`)
            T.expect(t, !pane.follow && button(), `no "Show new output" ${when}`)
        }

        // follows by default
        print(200)
        expectFollowing('after a burst')
        for(let i = 0; i < 5; i++) {
            print(3)
            t.wait(30)
        }
        expectFollowing('after a trickle')

        // wheel up, then the button
        t.wheel(list, 1200)
        T.waitFor(t, () => !pane.follow, 1000, 'the wheel to stop following')
        T.expect(t, !button(), 'button shown before any new output')
        expectStays('after the wheel')
        T.shot(t, 'new_output', out)
        // output of a process left out is not new output
        pane.newOutput = false
        pane.append('other', 'not shown', false)
        T.expect(t, !pane.newOutput, 'output not shown counted as new')
        print(1)
        T.clickOn(t, 'text=Show new output')
        expectFollowing('after the button')
        print(5)
        expectFollowing('after the button and more output')

        // scroll bar
        const dragBar = dy => t.drag(bar, bar.width / 2, (bar.position + bar.size / 2) * bar.height, 0, dy)
        dragBar(-200)
        expectStays('after dragging the scroll bar')
        dragBar(bar.height)
        print(5)
        expectFollowing('after dragging the scroll bar to the end')

        // wheel back to the end while output keeps coming
        t.wheel(list, 600)
        T.waitFor(t, () => !pane.follow, 1000, 'the wheel to stop following')
        for(let i = 0; i < 40 && !pane.follow; i++) {
            if(i % 4 === 0) print(1)
            t.wheel(list, -1200)
        }
        print(5)
        expectFollowing('after the wheel to the end')

        // at the cap, where the number of lines no longer changes
        pane.maxLines = 300
        print(300)
        for(let i = 0; i < 5; i++) {
            print(20)
            expectFollowing('at the cap')
        }
        t.wheel(list, 600)
        expectStays('at the cap')
        T.clickOn(t, 'text=Show new output')
        expectFollowing('after the button, at the cap')

        // a smaller window
        T.setWindowSize(t, 1200, 700)
        expectFollowing('after a resize')
    }
}
