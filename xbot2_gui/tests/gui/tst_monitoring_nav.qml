import QtQuick

import "lib.js" as T

// World view in Monitoring's 3D view: offered only while the server has
// navigation data (the mock has none: it is fed here), off by default (the
// robot still, 75 cm above the grid, the orbit camera); on, it asks for the
// nav_viz streams through client.nav, which subscribes each stream once for
// every view that wants it (Joy's too) and keeps it while any of them does.
QtObject {

    function near(a, b) {
        return Math.abs(a.x - b.x) < 1e-3 && Math.abs(a.y - b.y) < 1e-3 && Math.abs(a.z - b.z) < 1e-3
    }

    function run(t) {
        const out = Qt.application.arguments.find(a => a.startsWith('out:'))?.slice(4)

        T.setWindowSize(t, 1440, 960)
        T.waitItem(t, 'text~=Connected to', 15000)
        const client = t.window().items.home.client
        const nav = client.nav
        T.clickOn(t, 'text=Monitoring')
        const viewer = T.waitItem(t, 'robotViewer', 20000)
        t.wait(2000)

        // the mock server has no nav_viz: no world view offered
        T.expect(t, !nav.available, 'navigation data available on the mock')
        T.expect(t, t.find('worldViewToggle') === null, 'world view offered without navigation data')

        // data from now on (no more asking the server)
        viewer._navInfoPoll.running = false
        nav._applyInfo({success: true, available: true})
        const toggle = T.waitItem(t, 'worldViewToggle', 2000)

        // off: as before the world view existed
        T.expect(t, !toggle.checked && !viewer.worldView, 'world view on by default')
        T.expect(t, nav.streams.length === 0, `streams wanted with the world view off: ${nav.streams}`)
        T.expect(t, t.find('navViewMode') === null, 'camera choice shown with the world view off')
        const robot = viewer.robotState
        T.expect(t, near(robot.scenePosition, Qt.vector3d(0, 75, 0)),
                 `robot at ${robot.scenePosition}, expected 75 cm above the origin`)
        const up = robot.mapDirectionToScene(Qt.vector3d(0, 0, 1))
        T.expect(t, near(up, Qt.vector3d(0, 1, 0)), `robot z axis ${up}, expected up`)
        T.shot(t, 'off', out)

        // on: the streams, the camera choice, the nav camera
        t.click(toggle)
        T.waitFor(t, () => viewer.worldView, 2000, 'world view on')
        T.waitItem(t, 'navViewMode', 2000)
        const want = ['base_pose', 'heightmap', 'local_plan', 'global_plan']
        T.waitFor(t, () => want.every(s => nav._subscribed.includes(s)) && nav._subscribed.length === 4,
                  2000, `the four streams subscribed (${nav._subscribed})`)
        T.expect(t, near(robot.scenePosition, Qt.vector3d(0, 75, 0)), 'robot moved without a pose')

        // no position yet: said so, the robot in place
        const scene = viewer.navScene
        const statusText = () => t.find('worldViewStatusText')?.text ?? ''
        T.expect(t, scene.poseStatus === 'waiting' && scene.status === 'off', `status ${scene.poseStatus}`)
        T.expect(t, statusText() === 'Waiting for position…', `status text "${statusText()}"`)

        // a pose moves the robot, and its ghost with it
        client.navPoseReceived({pos: [1, 2, 0.5], rot: [0, 0, 0, 1], childFrame: ''})
        t.wait(200)
        // ros (x, y, z) m -> scene (x, z, -y) cm
        T.expect(t, near(robot.scenePosition, Qt.vector3d(100, 50, -200)),
                 `robot at ${robot.scenePosition} after the pose`)
        T.expect(t, near(viewer.robotCmd.scenePosition, robot.scenePosition), 'ghost left behind')
        T.expect(t, scene.status === 'ok' && statusText() === '', `status ${scene.status} "${statusText()}"`)
        T.shot(t, 'on', out)

        // no pose for a while: lost, the robot where it was last seen
        T.waitFor(t, () => scene.poseStatus === 'lost', scene.poseTimeoutS * 1000 + 1500, 'position lost')
        T.expect(t, scene.status === 'warn' && statusText().startsWith('Position lost · '),
                 `status ${scene.status} "${statusText()}"`)
        T.expect(t, near(robot.scenePosition, Qt.vector3d(100, 50, -200)), 'robot moved when the position was lost')
        T.shot(t, 'lost', out)

        // back: fresh again
        client.navPoseReceived({pos: [1, 2, 0.5], rot: [0, 0, 0, 1], childFrame: ''})
        T.waitFor(t, () => scene.status === 'ok', 2000, 'position back')

        // a height map not updated for a while: dimmed, said so
        scene._mapRxMs = Date.now() - (scene.heightMapTimeoutS + 2) * 1000
        scene._nowMs = Date.now()
        T.expect(t, scene.heightMapStale && scene.status === 'warn'
                 && statusText().startsWith('Map not updated · '), `map status "${statusText()}"`)
        scene._mapRxMs = 0
        T.waitFor(t, () => !scene.heightMapStale, 2000, 'map no longer stale')

        // the height map hidden: not asked for; the world grid shows instead
        T.clickOn(t, 'text=Map')
        T.waitFor(t, () => !nav._subscribed.includes('heightmap'), 2000, 'height map unsubscribed')

        // a second view of the same streams (Joy's) adds no subscription, and
        // going does not take them from this one
        const sent = []
        const record = () => sent.push([...nav._subscribed])
        nav._subscribedChanged.connect(record)
        nav.want('other view', ['base_pose', 'local_plan'])
        t.wait(200)
        T.expect(t, nav._subscribed.length === 3, `subscribed ${nav._subscribed}`)
        nav.want('other view', [])
        t.wait(200)
        T.expect(t, nav._subscribed.includes('base_pose') && nav._subscribed.includes('local_plan'),
                 'a view going took the streams from another')

        // Joy's view, then back to Monitoring: the streams pass from one view
        // to the other without being given up on the way
        T.clickOn(t, 'text=Joy')
        const joyView = T.waitItem(t, 'text=Show 3D view', 10000)
        t.click(joyView)
        t.wait(500)
        T.expect(t, ['base_pose', 'heightmap', 'local_plan', 'global_plan'].every(s => nav._subscribed.includes(s)),
                 `Joy's view streams: ${nav._subscribed}`)
        sent.length = 0
        T.clickOn(t, 'text=Monitoring')
        t.wait(500)
        T.expect(t, sent.every(s => s.includes('base_pose') && s.includes('local_plan')),
                 `streams given up on the way: ${JSON.stringify(sent)}`)
        T.expect(t, !nav._subscribed.includes('heightmap'), `height map kept for a hidden view: ${nav._subscribed}`)
        nav._subscribedChanged.disconnect(record)

        // the data gone: the world view off, its choice kept for when it is back
        nav._applyInfo({success: true, available: false})
        T.waitFor(t, () => !viewer.worldView && t.find('worldViewToggle') === null, 2000, 'world view withdrawn')
        T.waitFor(t, () => nav._subscribed.length === 0, 2000, `streams kept without data (${nav._subscribed})`)
        T.expect(t, near(robot.scenePosition, Qt.vector3d(0, 75, 0)), 'robot not at rest without data')
        nav._applyInfo({success: true, available: true})
        T.waitFor(t, () => viewer.worldView, 2000, 'world view back with the data')

        // off again: everything given up, the robot back at rest
        t.click(toggle)
        T.waitFor(t, () => nav._subscribed.length === 0, 2000, `streams given up (${nav._subscribed})`)
        T.expect(t, near(robot.scenePosition, Qt.vector3d(0, 75, 0)), 'robot not back at rest')
        T.expect(t, t.find('text=Map') === null, 'navigation options shown with the world view off')
    }
}
