import QtQuick

import Common

import "lib.js" as T

// Notifications: the bell badge, Home's latest notifications, the panel
// (filter, mark read, clear), merging repeats, dropping duplicates from the
// server, opening the page an action points to, and turning pop-ups off.
QtObject {

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)
        const store = CommonProperties.notifications
        const bell = () => t.find('notificationsButton')

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        // right after connecting the link is not measured yet: unknown, not broken
        T.expect(t, t.find('text~=UDP not working') === null, 'UDP reported broken before measuring')
        T.waitItem(t, 'text=Latest notifications')
        // start from an empty list: the server's history depends on what ran before
        const client = t.window().items.home.client
        T.waitFor(t, () => client._notifFetchedOnce, 5000, 'notification history')
        // and what the robot reports right after connecting (e.g. a battery
        // below the server's limit): notified on any page, see RobotState.qml
        T.waitFor(t, () => client.isFinalized, 15000, 'joint info')
        t.wait(1000)
        store.clear()
        store.info('Test info message', 'test')
        T.waitItem(t, 'text=No warnings or errors')

        // an error from the GUI itself: a wrong admin password, twice
        T.clickOn(t, 'text=GUI settings')
        T.fill(t, 'placeholderText=Password', 'wrong')
        T.clickOn(t, 'text=Unlock')
        T.clickOn(t, 'text=Unlock')
        T.clickOn(t, 'closeSettings')
        T.waitGone(t, 'text~=Saved on this device')

        // repeats merge into one entry, counted once in the badge
        T.waitItem(t, 'text=Password is not correct  ×2')
        T.expect(t, bell().badgeNum === 1, `badge is ${bell().badgeNum}, expected 1`)

        // the panel: problems by default, info on request
        T.clickOn(t, 'text=Show all')
        T.waitItem(t, 'text=Mark all read')
        T.waitItem(t, 'text~=ui · ')
        T.expect(t, t.find('text=Test info message') === null, 'info shown with the default filter')
        T.shot(t, 'panel', out)
        T.clickOn(t, 'text=Info')
        T.waitItem(t, 'text=Test info message')
        T.clickOn(t, 'text=Errors and warnings')
        T.waitGone(t, 'text=Test info message')

        // mark all read clears the badge
        T.clickOn(t, 'text=Mark all read')
        T.waitFor(t, () => bell().badgeNum === 0, 2000, 'badge to clear')
        T.clickOn(t, 'closeNotifications')
        T.waitGone(t, 'text=Mark all read')

        // a server message arriving twice (live and from the history) is one entry
        const before = store.entries.count
        const serverMsg = {type: 'server_log', txt: 'sensors exited with code 3', severity: 2,
                           seq: 41, server_id: 'test-run', ts: Date.now() / 1000, source: 'process',
                           action: {page: 'Process', target: 'sensors'}, key: 'process:sensors'}
        store.postServerMessage(serverMsg)
        store.postServerMessage(serverMsg)
        T.expect(t, store.entries.count === before + 1,
                 `duplicate server message added twice (${store.entries.count - before} entries)`)
        T.waitFor(t, () => bell().badgeNum === 1, 2000, 'badge for the server error')

        // history fetched after connecting arrives read: no badge
        store.postServerMessage(Object.assign({}, serverMsg, {seq: 40, txt: 'old news', key: 'old'}), true)
        T.expect(t, bell().badgeNum === 1, `history counted as unread (badge ${bell().badgeNum})`)

        // the action opens the page it names
        T.clickOn(t, 'notificationsButton')
        T.clickOn(t, 'text=Open in Process')
        T.waitGone(t, 'text=Mark all read')
        T.waitGone(t, 'text=Latest notifications')
        T.expect(t, bell().badgeNum === 0, 'closing the panel did not mark everything read')
        T.shot(t, 'after-action', out)

        // clear all
        T.clickOn(t, 'notificationsButton')
        T.clickOn(t, 'text=Clear all')
        T.waitItem(t, 'text=No notifications')
        T.clickOn(t, 'closeNotifications')

        // pop-ups: an error pops up; turned off in the settings, it only
        // reaches the bell, and the one shown goes away
        const popup = t.find('notificationPopup')
        store.error('First popup error', 'test')
        T.waitFor(t, () => popup.showPopup, 2000, 'error pop-up')
        T.clickOn(t, 'text=Home')
        T.clickOn(t, 'text=GUI settings')
        const toggle = T.waitItem(t, 'name=Notification pop-ups')
        T.expect(t, toggle.checked, 'pop-ups not on by default')
        T.clickOn(t, 'name=Notification pop-ups')
        try {
            T.waitFor(t, () => !popup.showPopup, 2000, 'shown pop-up to hide')
            T.clickOn(t, 'closeSettings')
            T.waitGone(t, 'text~=Saved on this device')
            const badge = bell().badgeNum
            store.error('Second popup error', 'test')
            T.waitFor(t, () => bell().badgeNum === badge + 1, 2000, 'badge for the error')
            t.wait(500)
            T.expect(t, !popup.showPopup, 'error popped up with pop-ups off')
        } finally {
            // the setting is saved on this device: back on for the next run
            CommonProperties.config.showNotificationPopups = true
        }
    }
}
