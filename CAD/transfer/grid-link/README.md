# RAGNAR Grid-Link paddle P2 — HOLD
Local proof of a replaceable four-hole paddle using two goBILDA 3308-0008-0003 steel 8mm (05B) Grid-Links and 3307-4008-0010 10T REX hubs. Two side-by-side, phased chain loops would allow removal of the paddle at its four screws without splitting the chain. Ownership of Grid-Links/steel chain, chain tool and sprockets is not confirmed, so treat SKU list as a design choice only. Plastic Grid-Chain is not assumed equivalent.

Download the OEM CAD from goBILDA's matching part pages or direct archive naming https://www.gobilda.com/content/step_files/SKU.zip . Official archive SHA256:
- 3308-0008-0003: 373b9b3c3e426b0a3e100351cf31e54b87f6529829e83118d449bbff7d0a37e8
- 3307-4008-0010: 30c1df1706891b4fb5f6bec286af7d8cc6e25e7fbbdf9a8fae8592701918d37e
- 3313-0108-0050 alternative reference: 4d0e98d7550356f1019fac872ec02f838e2580ce9d571f6f6ee28e82fc982667

Run datum.py to convert OEM STEP to BREP and grid_paddle.py for local STEP and exact overlap/readback. The printed blade and apertures are editable. The four M4 holes align to OEM hole centers. Paddle vs link has zero positive-volume overlap at the flat face, and paddle vs sprocket geometry has zero overlap at all 11 sampled rotations and two phases, with no installed fasteners or neighboring links. Each STEP readback has 17 bodies. That is not a physical tolerance, sprocket selection or print authorization. Check fasteners/adjacent links, fit, under-load turnover, retained assembly, and power first.

The separate actual-body motor searches in motor_grid.json and motor_rightangle.json rejected every sampled placement with the current conservative balls and fixed cassette. They do not rule out a revised compact motor mount position, drive at a different elevation, smaller allowed motor, or moving adjacent structure.
