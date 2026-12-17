import QtQuick

// Every notification of this session, newest first. One store, read by the
// bell badge, the notifications panel, the toast and the Home page.
//
// Producers call info(), warning(), error() (unchanged API) or post() with
// more detail. Server messages (server_log) arrive through post() too.
Item {

    // severity: 0 info, 1 warning, 2 error
    // action: page to open (actionPage) and item in it (actionTarget)
    // count: how many times it repeated (same key)
    property ListModel entries: ListModel {}

    readonly property int unreadErrors: _unread[2]
    readonly property int unreadWarnings: _unread[1]
    readonly property int maxEntries: 500

    // changes on every change of entries: bind to it to recompute latest()
    property int revision: 0

    // repeats of the same key within this window update one entry
    property int mergeWindowMs: 10 * 60 * 1000

    signal newInfo(string txt, string name)
    signal newWarning(string txt, string name)
    signal newError(string txt, string name)

    // ask the window to show the notifications panel
    signal panelRequested()

    // ask the window to open a page (and an item in it)
    signal actionRequested(string page, string target)

    function info(txt, name = 'ui') {
        post({text: txt, source: name, severity: 0})
    }

    function warning(txt, name = 'ui') {
        post({text: txt, source: name, severity: 1})
    }

    function error(txt, name = 'ui') {
        post({text: txt, source: name, severity: 2})
    }

    function message(txt, name = 'ui', severity = 0) {
        post({text: txt, source: name, severity: severity})
    }

    // n: {text, source, severity, key, action: {page, target}, time (ms),
    //     uid (to drop duplicates), read (add as already read)}
    function post(n) {

        const severity = n.severity ?? 0
        const source = n.source ?? 'ui'
        const text = String(n.text ?? '')
        const time = n.time ?? Date.now()
        const key = n.key ?? `${source}|${text}`
        const unread = !n.read

        if(n.uid) {
            if(_seen[n.uid]) return
            _seen[n.uid] = true
        }

        // info stays in the Alerts panel; the console shows it only with
        // --verbose. History fetched on connection (n.read) was printed by
        // the session that saw it happen: not again here.
        if(!n.read) {
            const line = `[${['info', 'warning', 'error'][severity] ?? severity}][${source}] ${text}`
            if(severity >= 2) console.error(line)
            else if(severity === 1) console.warn(line)
            else console.info(line)
        }

        // merge with a recent entry about the same thing
        const limit = Math.min(entries.count, 50)
        for(let i = 0; i < limit; i++) {
            const e = entries.get(i)
            if(e.key !== key) continue
            if(time - e.time > mergeWindowMs) break
            if(e.unread) _addUnread(e.severity, -1)
            entries.set(i, {
                time: Math.max(time, e.time),
                count: e.count + 1,
                unread: unread || e.unread,
                // the latest text says the latest state (e.g. "answering again")
                text: text,
                severity: severity,
                actionPage: n.action?.page ?? e.actionPage,
                actionTarget: n.action?.target ?? e.actionTarget
            })
            if(unread || e.unread) _addUnread(severity, 1)
            entries.move(i, 0, 1)
            revision++
            _emit(severity, text, source, unread)
            return
        }

        entries.insert(0, {
            uid: n.uid ?? '',
            time: time,
            severity: severity,
            source: source,
            text: text,
            key: key,
            count: 1,
            unread: unread,
            actionPage: n.action?.page ?? '',
            actionTarget: n.action?.target ?? ''
        })

        if(unread) _addUnread(severity, 1)

        while(entries.count > maxEntries) {
            const last = entries.get(entries.count - 1)
            if(last.unread) _addUnread(last.severity, -1)
            entries.remove(entries.count - 1)
        }

        revision++
        _emit(severity, text, source, unread)
    }

    // a server_log message from the server, live or from GET /notifications
    function postServerMessage(obj, read = false) {
        post({
            text: obj.txt,
            severity: obj.severity ?? 0,
            source: obj.source ?? 'server',
            key: obj.key,
            action: obj.action,
            time: obj.ts ? obj.ts * 1000 : Date.now(),
            uid: obj.seq ? `${obj.server_id}:${obj.seq}` : undefined,
            read: read
        })
    }

    function markAllRead() {
        for(let i = 0; i < entries.count; i++) {
            if(entries.get(i).unread) entries.setProperty(i, 'unread', false)
        }
        _unread = [0, 0, 0]
        revision++
    }

    function clear() {
        entries.clear()
        _unread = [0, 0, 0]
        revision++
    }

    // the latest entries with severity >= minSeverity, newest first
    function latest(n, minSeverity = 1) {
        let result = []
        for(let i = 0; i < entries.count && result.length < n; i++) {
            const e = entries.get(i)
            if(e.severity < minSeverity) continue
            result.push({time: e.time, severity: e.severity, source: e.source, text: e.text,
                         count: e.count, unread: e.unread,
                         actionPage: e.actionPage, actionTarget: e.actionTarget})
        }
        return result
    }

    //
    id: root

    property var _unread: [0, 0, 0]
    property var _seen: ({})

    function _addUnread(severity, delta) {
        let u = _unread.slice()
        u[severity] = Math.max(0, (u[severity] ?? 0) + delta)
        _unread = u
    }

    function _emit(severity, text, source, unread) {
        // old messages fetched after (re)connecting do not pop up
        if(!unread) return
        if(severity === 0) newInfo(text, source)
        else if(severity === 1) newWarning(text, source)
        else newError(text, source)
    }
}
