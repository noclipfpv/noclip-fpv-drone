#!/usr/bin/env sh
# Rebuilds osd.gfx: the Betaflight fonts (.mcm, from Betaflight Configurator, GPL-3.0) to Glyphs.hx,
# then the movie (Haxe 4, AS3, 1920x1080, uncompressed), then SWF -> GFX.
set -eu
cd "$(dirname "$0")"
python3 -I mcm2hx.py Glyphs.hx betaflight-default.mcm betaflight-bold.mcm
haxe -cp . -main Osd -swf osd.swf -swf-version 10 -D swf-header=1920:1080:30:000000 -D no-swf-compress \
  -D swf-script-timeout=5 --macro 'addGlobalMetadata("flash.Boot", "@:build(OsdBuild.rootFields())", false)' "$@"
python3 -I ../../../crates/noclip/menu/swf2gfx.py osd.swf osd.gfx
printf 'osd.gfx: %s bytes, header %s\n' "$(wc -c < osd.gfx | tr -d ' ')" "$(head -c 3 osd.gfx)"
