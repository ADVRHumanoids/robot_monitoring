.pragma library

// Helpers for GUI test scripts run with `xbot2_gui --test <script.qml>`.
// `t` is the TestDriver (see testdriver.h).

function fail(t, message) {
    throw new Error(`${message}\nvisible texts: ${t.visibleTexts().join(' | ')}`)
}

function expect(t, condition, message) {
    if(!condition) fail(t, message)
}

// poll cond() until it returns something truthy
function waitFor(t, cond, timeoutMs, what) {
    const end = Date.now() + timeoutMs
    while(Date.now() < end) {
        const value = cond()
        if(value) return value
        t.wait(50)
    }
    fail(t, `timed out after ${timeoutMs} ms waiting for ${what}`)
}

function waitItem(t, query, timeoutMs = 5000) {
    return waitFor(t, () => t.find(query), timeoutMs, `"${query}"`)
}

function waitGone(t, query, timeoutMs = 5000) {
    waitFor(t, () => t.find(query) === null, timeoutMs, `"${query}" to disappear`)
    // a closing popup's content hides before its modal dimmer finishes
    // fading out, and the dimmer still swallows clicks
    t.wait(400)
}

// scroll every Flickable around the item so that the item is in view: what a
// page holds above it (a connected gamepad, say) can push it off screen
function scrollIntoView(t, item) {
    let moved = false
    for(let p = item.parent; p; p = p.parent) {
        if(p.contentY === undefined || p.contentItem === undefined) continue
        const top = item.mapToItem(p.contentItem, 0, 0).y
        const maxY = Math.max(0, p.contentHeight - p.height)
        let y = p.contentY
        if(top < y) y = top
        else if(top + item.height > y + p.height) y = top + item.height - p.height
        y = Math.min(Math.max(y, 0), maxY)
        if(y !== p.contentY) {
            p.contentY = y
            moved = true
        }
    }
    if(moved) t.wait(100)
}

// wait until the item stops moving (lists and details animate) and its
// center is not clipped away by a container that is still opening
function waitSettled(t, item, inView = true, timeoutMs = 2000) {
    const center = () => item.mapToItem(null, item.width / 2, item.height / 2)
    const unclipped = () => {
        for(let p = item.parent; p; p = p.parent) {
            if(!p.clip) continue
            const c = item.mapToItem(p, item.width / 2, item.height / 2)
            if(c.x < 0 || c.y < 0 || c.x > p.width || c.y > p.height) return false
        }
        return true
    }
    let last = center()
    waitFor(t, () => {
        t.wait(60)
        const now = center()
        const still = Math.abs(now.x - last.x) < 0.5 && Math.abs(now.y - last.y) < 0.5
        last = now
        return still && (!inView || unclipped())
    }, timeoutMs, 'item to settle')
}

function clickOn(t, query, timeoutMs = 5000) {
    const item = waitItem(t, query, timeoutMs)
    waitSettled(t, item, false)
    scrollIntoView(t, item)
    waitSettled(t, item)
    expect(t, t.click(item), `cannot click "${query}"`)
    return item
}

// replace the text of the field matching the query
function fill(t, query, text) {
    clickOn(t, query)
    t.key(0x41 /* Key_A */, 0x04000000 /* ControlModifier */)
    t.type(text)
}

function setWindowSize(t, w, h) {
    t.window().width = w
    t.window().height = h
    t.wait(200)
}

// screenshots go to $XBOT2_GUI_TEST_OUT when set
function shot(t, name, outDir) {
    if(!outDir) return
    t.wait(300)  // let open/close animations finish
    t.grab(`${outDir}/${name}`)
}

// first visible descendant of item for which pred(child) is true
function findWithin(item, pred) {
    for(const child of item.children) {
        if(!child.visible) continue
        if(pred(child)) return child
        const found = findWithin(child, pred)
        if(found) return found
    }
    return null
}
