import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
import Common
import Font

// A compact tool button. Set `glyph` to a Material Symbols codepoint
// (MaterialSymbolNames) to show an icon, `glyphColor` to tint it; `tip`
// gives it a tooltip and an accessible name. Without a glyph it shows
// `text` with the font its caller sets, as before.
ToolButton {

    property string glyph: ''
    property color glyphColor: 'transparent'
    property int glyphSize: 20
    // the filled style of the symbol, for small shapes such as play and stop
    property bool glyphFilled: false
    property string tip: ''

    //
    id: root

    Layout.preferredWidth: implicitWidth - 8

    Accessible.name: tip !== '' ? tip : text
    ToolTip.visible: tip !== '' && hovered
    ToolTip.text: tip
    ToolTip.delay: 600

    // applied only when a glyph is set, so callers using text are unaffected
    function _applyGlyph() {
        if(glyph === '') return
        text = glyph
        font.family = syms.font.family
        font.pixelSize = glyphSize
        if(glyphColor.a > 0) Material.foreground = glyphColor
    }

    onGlyphChanged: _applyGlyph()
    onGlyphColorChanged: _applyGlyph()
    onGlyphFilledChanged: _applyGlyph()
    // the symbol fonts load asynchronously
    readonly property string _symbolFamily: syms.font.family
    on_SymbolFamilyChanged: _applyGlyph()
    Component.onCompleted: _applyGlyph()

    MaterialSymbols {
        id: syms
        filled: root.glyphFilled
    }
}
