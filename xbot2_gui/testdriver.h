#ifndef TESTDRIVER_H
#define TESTDRIVER_H

#include <QObject>
#include <QPointer>
#include <QQuickItem>
#include <QQuickWindow>
#include <QQmlEngine>
#include <QVariantList>

// Drives the running GUI from a QML test script, for automated tests.
//
// Enabled only by `xbot2_gui --test <script.qml>`. The script's root object
// must define `function run(t)`; `t` is this driver. The process exits with
// 0 when run() returns, 1 when it throws. Works with QT_QPA_PLATFORM=offscreen.
//
// Queries for find(): "text=Connect" (exact), "text~=Connected to" (contains),
// any property works the same way ("placeholderText=Port"); a bare word
// matches objectName. Only visible items are returned.
class TestDriver : public QObject
{
    Q_OBJECT

public:

    TestDriver(QQmlEngine *engine, const QString &scriptPath, QObject *parent = nullptr);

    // run the script once the main window exists
    void start(QQuickWindow *window);

    // first visible item matching the query, or null
    Q_INVOKABLE QQuickItem *find(const QString &query) const;

    // every visible item matching the query
    Q_INVOKABLE QVariantList findAll(const QString &query) const;

    // left click at the item's center; false if it is not visible
    Q_INVOKABLE bool click(QQuickItem *item);

    // one turn of the mouse wheel over the item's center; a notch is 120,
    // positive scrolls up
    Q_INVOKABLE bool wheel(QQuickItem *item, int angleDelta);

    // press at a point of the item (its coordinates), move by dx, dy, release
    Q_INVOKABLE bool drag(QQuickItem *item, qreal x, qreal y, qreal dx, qreal dy);

    // type text into the item with active focus
    Q_INVOKABLE void type(const QString &text);

    // press and release one key (a Qt.Key_* value), with optional
    // modifiers (Qt.ControlModifier, ...)
    Q_INVOKABLE void key(int key, int modifiers = 0);

    // keep the event loop running for ms milliseconds
    Q_INVOKABLE void wait(int ms);

    // save a screenshot; '.png' is appended when missing
    Q_INVOKABLE bool grab(const QString &path);

    // visible texts, to debug a failing query
    Q_INVOKABLE QStringList visibleTexts() const;

    Q_INVOKABLE void log(const QString &message) const;

    Q_INVOKABLE QQuickWindow *window() const { return _window; }

private:

    void runScript();

    bool matches(QQuickItem *item, const QString &query) const;

    QList<QQuickItem *> visibleItems() const;

    QQmlEngine *_engine;
    QString _scriptPath;
    QPointer<QQuickWindow> _window;
};

#endif // TESTDRIVER_H
