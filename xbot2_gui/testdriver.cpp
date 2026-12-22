#include "testdriver.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QEventLoop>
#include <QFileInfo>
#include <QGuiApplication>
#include <QJSValue>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QQmlComponent>
#include <QTimer>
#include <QWheelEvent>

#include <cstdio>

TestDriver::TestDriver(QQmlEngine *engine, const QString &scriptPath, QObject *parent)
    : QObject(parent),
      _engine(engine),
      _scriptPath(QFileInfo(scriptPath).absoluteFilePath())
{
    QQmlEngine::setObjectOwnership(this, QQmlEngine::CppOwnership);
}

void TestDriver::start(QQuickWindow *window)
{
    _window = window;
    // let the first frame and the pages load before the script starts
    QTimer::singleShot(0, this, &TestDriver::runScript);
}

void TestDriver::runScript()
{
    QQmlComponent component(_engine, QUrl::fromLocalFile(_scriptPath));

    QObject *script = component.create();

    if(!script)
    {
        fprintf(stderr, "TEST ERROR: cannot load %s\n%s\n",
                qPrintable(_scriptPath), qPrintable(component.errorString()));
        QCoreApplication::exit(2);
        return;
    }

    QJSValue scriptValue = _engine->newQObject(script);
    QJSValue run = scriptValue.property("run");

    if(!run.isCallable())
    {
        fprintf(stderr, "TEST ERROR: %s has no run(t) function\n", qPrintable(_scriptPath));
        QCoreApplication::exit(2);
        return;
    }

    QJSValue result = run.callWithInstance(scriptValue, {_engine->newQObject(this)});

    if(result.isError())
    {
        fprintf(stderr, "TEST FAILED: %s\n%s\n",
                qPrintable(result.toString()),
                qPrintable(result.property("stack").toString()));
        QCoreApplication::exit(1);
        return;
    }

    fprintf(stderr, "TEST PASSED: %s\n", qPrintable(QFileInfo(_scriptPath).fileName()));
    QCoreApplication::exit(0);
}

QList<QQuickItem *> TestDriver::visibleItems() const
{
    QList<QQuickItem *> result;

    if(!_window)
    {
        return result;
    }

    // breadth first, so containers (e.g. a Button) come before their parts
    QList<QQuickItem *> queue { _window->contentItem() };

    while(!queue.isEmpty())
    {
        QQuickItem *item = queue.takeFirst();

        if(!item->isVisible() || item->opacity() <= 0.0)
        {
            continue;
        }

        result.append(item);

        const auto children = item->childItems();
        queue.append(children);
    }

    return result;
}

bool TestDriver::matches(QQuickItem *item, const QString &query) const
{
    const int contains = query.indexOf("~=");
    const int equals = query.indexOf('=');

    if(equals < 0)
    {
        return item->objectName() == query;
    }

    const bool isContains = contains >= 0 && contains < equals;
    const QString name = query.left(isContains ? contains : equals);
    const QString expected = query.mid(isContains ? contains + 2 : equals + 1);

    const QVariant value = item->property(name.toUtf8().constData());

    if(!value.isValid())
    {
        return false;
    }

    const QString actual = value.toString();

    return isContains ? actual.contains(expected) : actual == expected;
}

QQuickItem *TestDriver::find(const QString &query) const
{
    for(QQuickItem *item : visibleItems())
    {
        if(matches(item, query))
        {
            return item;
        }
    }

    return nullptr;
}

QVariantList TestDriver::findAll(const QString &query) const
{
    QVariantList result;

    for(QQuickItem *item : visibleItems())
    {
        if(matches(item, query))
        {
            result.append(QVariant::fromValue(item));
        }
    }

    return result;
}

bool TestDriver::click(QQuickItem *item)
{
    if(!_window || !item || !item->isVisible())
    {
        return false;
    }

    const QPointF pos = item->mapToScene(QPointF(item->width() / 2, item->height() / 2));
    const QPointF global = _window->mapToGlobal(pos);

    QMouseEvent press(QEvent::MouseButtonPress, pos, global,
                      Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QCoreApplication::sendEvent(_window, &press);

    QMouseEvent release(QEvent::MouseButtonRelease, pos, global,
                        Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QCoreApplication::sendEvent(_window, &release);

    wait(50);

    return true;
}

bool TestDriver::wheel(QQuickItem *item, int angleDelta)
{
    if(!_window || !item || !item->isVisible())
    {
        return false;
    }

    const QPointF pos = item->mapToScene(QPointF(item->width() / 2, item->height() / 2));

    QWheelEvent event(pos, _window->mapToGlobal(pos), QPoint(), QPoint(0, angleDelta),
                      Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    // Flickable works out its speed from the time between events
    event.setTimestamp(QDateTime::currentMSecsSinceEpoch());
    QCoreApplication::sendEvent(_window, &event);

    wait(50);

    return true;
}

bool TestDriver::drag(QQuickItem *item, qreal x, qreal y, qreal dx, qreal dy)
{
    if(!_window || !item || !item->isVisible())
    {
        return false;
    }

    const QPointF from = item->mapToScene(QPointF(x, y));
    const int steps = 10;

    auto send = [this](QEvent::Type type, QPointF pos, Qt::MouseButton button, Qt::MouseButtons buttons)
    {
        QMouseEvent event(type, pos, _window->mapToGlobal(pos), button, buttons, Qt::NoModifier);
        QCoreApplication::sendEvent(_window, &event);
        wait(20);
    };

    send(QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);

    for(int i = 1; i <= steps; i++)
    {
        send(QEvent::MouseMove, from + QPointF(dx, dy) * i / steps, Qt::NoButton, Qt::LeftButton);
    }

    send(QEvent::MouseButtonRelease, from + QPointF(dx, dy), Qt::LeftButton, Qt::NoButton);

    return true;
}

void TestDriver::type(const QString &text)
{
    if(!_window)
    {
        return;
    }

    for(const QChar c : text)
    {
        QKeyEvent press(QEvent::KeyPress, 0, Qt::NoModifier, QString(c));
        QCoreApplication::sendEvent(_window, &press);
        QKeyEvent release(QEvent::KeyRelease, 0, Qt::NoModifier, QString(c));
        QCoreApplication::sendEvent(_window, &release);
    }

    wait(20);
}

void TestDriver::key(int key, int modifiers)
{
    if(!_window)
    {
        return;
    }

    const auto mods = Qt::KeyboardModifiers(modifiers);
    QKeyEvent press(QEvent::KeyPress, key, mods);
    QCoreApplication::sendEvent(_window, &press);
    QKeyEvent release(QEvent::KeyRelease, key, mods);
    QCoreApplication::sendEvent(_window, &release);

    wait(20);
}

void TestDriver::wait(int ms)
{
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

bool TestDriver::grab(const QString &path)
{
    if(!_window)
    {
        return false;
    }

    QString file = path;

    if(!file.endsWith(".png"))
    {
        file += ".png";
    }

    return _window->grabWindow().save(file, "PNG");
}

QStringList TestDriver::visibleTexts() const
{
    QStringList texts;

    for(QQuickItem *item : visibleItems())
    {
        const QVariant text = item->property("text");

        if(text.isValid() && !text.toString().isEmpty())
        {
            texts.append(text.toString());
        }
    }

    texts.removeDuplicates();

    return texts;
}

void TestDriver::log(const QString &message) const
{
    fprintf(stderr, "TEST: %s\n", qPrintable(message));
}
