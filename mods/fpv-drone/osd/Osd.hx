// The Betaflight OSD movie of Noclip FPV Drone: the 30 x 16 character grid libfpv's Betaflight draws,
// in Betaflight's own MAX7456 fonts (white pixels over their black outline), over the game.
// Glyphs are drawn as rectangles from Glyphs.hx (no embedded fonts), each cell redrawn only when
// its character changes.
// The mod calls `root.noclip_osd(rows, style, x, y, w, h)` whenever the grid changes and
// `root.noclip_osd_hide()` when it goes away; the game draws the movie every frame by itself.
//
// Build: ./build.sh (needs Haxe 4); osd.gfx is committed.

import flash.display.Shape;
import flash.display.Sprite;

class OsdView extends Sprite {
	public static inline var ROWS = 16;
	public static inline var COLS = 30;

	var cells:Array<Shape> = [];
	var codes:Array<Int> = [];
	var parsed:Array<Array<Array<Int>>> = [[], []];
	var style = 0;

	public function new() {
		super();
		for (r in 0...ROWS) {
			for (c in 0...COLS) {
				var s = new Shape();
				s.x = c * 12;
				s.y = r * 18;
				addChild(s);
				cells.push(s);
				codes.push(32);
			}
		}
		visible = false;
	}

	/** The runs of glyph `code` in font `font`: black (x, y, w)..., -1, white (x, y, w)... */
	function runs(font:Int, code:Int):Array<Int> {
		var cache = parsed[font];
		var r = cache[code];
		if (r != null) return r;
		r = [];
		var parts = Glyphs.data[font][code].split("|");
		for (k in 0...2) {
			if (k == 1) r.push(-1);
			var p = parts.length > k ? parts[k] : "";
			if (p == "") continue;
			for (v in p.split(" ")) r.push(Std.parseInt(v));
		}
		cache[code] = r;
		return r;
	}

	function draw(cell:Shape, code:Int) {
		var g = cell.graphics;
		g.clear();
		var r = runs(style, code);
		var i = 0;
		var color = 0x000000;
		g.beginFill(color, 1.0);
		while (i < r.length) {
			if (r[i] == -1) {
				g.endFill();
				g.beginFill(0xFFFFFF, 1.0);
				i++;
				continue;
			}
			g.drawRect(r[i], r[i + 1], r[i + 2], 1);
			i += 3;
		}
		g.endFill();
	}

	/**
	 * Shows the grid: `rows` holds up to 16 rows separated by "\n" (each up to 30 characters,
	 * U+E000 + Betaflight font code; missing ones are blank); `fontStyle` 0 default, 1 bold; the
	 * grid fills x, y, w, h (stage pixels, 1920 x 1080).
	 */
	@:keep public function noclip_osd(rows:String, fontStyle:Int, x:Float, y:Float, w:Float, h:Float):String {
		var s = fontStyle == 1 ? 1 : 0;
		var restyle = s != style;
		style = s;
		var lines = rows == null ? [] : rows.split("\n");
		for (r in 0...ROWS) {
			var line = r < lines.length ? lines[r] : "";
			for (c in 0...COLS) {
				var code = 32;
				if (c < line.length) {
					code = line.charCodeAt(c) - 0xE000;
					if (code < 0 || code > 255) code = 32;
				}
				var i = r * COLS + c;
				if (restyle || codes[i] != code) {
					codes[i] = code;
					draw(cells[i], code);
				}
			}
		}
		// The game's UI view is larger than the 1920 x 1080 stage (3840 x 2160 seen under larp), and
		// shows the stage unscaled from its top-left corner: place the grid in the view's own pixels.
		var k = 1.0;
		if (stage != null && stage.stageWidth > 0 && stage.stageHeight > 0) k = Math.min(stage.stageWidth / 1920, stage.stageHeight / 1080);
		this.x = x * k;
		this.y = y * k;
		scaleX = w * k / (COLS * 12);
		scaleY = h * k / (ROWS * 18);
		visible = true;
		return stage == null ? "no stage" : "stage " + stage.stageWidth + "x" + stage.stageHeight;
	}

	@:keep public function noclip_osd_hide():Bool {
		visible = false;
		return true;
	}
}

class Osd {
	static function main() {
		var v = new OsdView();
		var root:Dynamic = flash.Lib.current;
		root.addChild(v);
		root.noclip_osd = v.noclip_osd;
		root.noclip_osd_hide = v.noclip_osd_hide;
		#if osd_preview
		var r = [];
		for (i in 0...16) {
			var s = "";
			for (c in 0...30) s += String.fromCharCode(0xE000 + ((i * 30 + c) % 256));
			r.push(s);
		}
		v.noclip_osd(r.join("\n"), 0, 240, 0, 1440, 1080);
		#end
	}
}
