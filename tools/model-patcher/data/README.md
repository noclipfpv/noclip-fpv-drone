# Model data (not in this repository)

`delta.bin` (282,624 bytes) goes here to build the patcher. It is the race drone's region of GTA VI's
`levels.rpf` (build 1.0.2.1, offset 0x115bf54000) XOR-ed with the same region holding the 5-inch
model. It contains the converted 5-inch model, which is based on "FPV Drone Low-poly" by
DmytriiModels (CGTrader, Royalty Free license): it is **not** covered by the GPL and is not published
here. The built patcher ships only in the Noclip FPV Drone Replacement release package.

Without it the build fails (`include_bytes!`). Expected SHA-256 of the region:
stock `e9696ce322f6d247a803d7cb66439112289ecaf8f69db6425cef088bc394ef6d`,
5-inch `829d2e91b566f4f0e67d02856899bff4e3b525b24585cde5f8eb7361256e025f`.
