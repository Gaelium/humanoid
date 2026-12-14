# FABLE_COST · independent cost and buildability review

Desk study of 13 December 2026 for the owner. **Nothing has been bought, quoted, built or measured.**
Every price in this file is an estimate until a supplier quotation exists. Currency is US dollars for one
machine delivered in the United States. The machine-readable bill is `fable/design/bom.json`; the tables
between `<!-- cost:... -->` markers are generated from it by `python -m fable.cost --write` and checked by
`fable/tests/test_cost.py`. Working notes are in `.local/fable/notes/cost.md`.

Evidence classes used below: **M** simulation with accurate scene state, **E** simulation with delayed and
lossy control, **A** autonomy from deployable observations, **P** physical. No P result exists for any part
of this machine. Statics and bending figures in section 4 are **desk calculations** made for this review;
they are not simulation results.

## 1. Answer first

1. **No complete machine of this design has an expected cost near USD 2,500.** The checkpoint's own most
   favourable figure, USD 2,777.56, reproduces exactly from its scripts, but it leaves out lines the
   machine cannot work without and prices 47 of its 58 lines below what I expect to pay.
2. The same 58 lines at independent prices come to about **USD 3,894** (configuration R below).
3. The cheapest machine I would call credible is a **one-arm first stage on the full base**: expected
   **USD 3,476** (low 2,241, high 6,177). Its low case, which assumes the checkpoint's allowances all hold,
   is the only total of mine under USD 2,500.
4. The complete two-arm machine the checkpoint intends, with the missing lines added, is expected at
   **USD 4,860** (low 3,140, high 8,609). That is the machine the owner's list of chores needs, and it is
   about 94 % over the target. I do not have an honest two-arm configuration near USD 2,500.
5. With a further USD 1,048 I would add, in this order, a lithium iron phosphate battery, geared CAN
   actuators at shoulder and elbow, and a second depth camera: expected **USD 5,908**.
6. Recommendation: if the budget is the constraint, buy the one-arm stage first and add the second arm
   (about USD 1,384 more) only after single-arm work has been shown on hardware and two-arm and laundry
   work has been shown at least in simulation. Today neither exists.

The low and high totals add every line at its low or high bound. They bracket the estimate; they are not a
confidence interval. If line errors were independent the expected totals would move by about −USD 200 to
−320 and +USD 440 to +640; they are not independent (tariffs, and my own judgement, move many lines together), so I would
plan on the expected figure plus 15 %.

## 2. The checkpoint bill, reproduced and judged line by line

### 2.1 Reproduction

I ran the inherited functions without writing any inherited file (`scripts.bom.make` with a scratch
target, `scripts.hand_cost.report`, `scripts.optical_cost.tables`, `scripts.view_cost.prices`).

| Step in the checkpoint's own costing | Script | Figure reproduced |
|---|---|---:|
| Belt drive, US stock | `scripts/bom.py` | $2,544.04 |
| Belt drive, pooled import (its within-target case; adverse case 2,882.20) | `scripts/bom.py` | $2,491.30 |
| CAN joint drives instead of belt | `scripts/bom.py` | $2,881.60 |
| Pooled belt with two economy hands | `scripts/hand_cost.py` | $2,693.06 |
| With the optical jaw readout (adverse case 3,161.56) | `scripts/optical_cost.py` | $2,736.10 |
| With the outboard frame | constant in `scripts/view_cost.py` | $2,766.01 |
| With the right-post camera mount | `scripts/view_cost.py` | $2,777.56 |
| With the conditional camera relay computer | `scripts/view_cost.py` | $2,919.06 |

The regenerated `BOM.md` and `hand-cost.md` are byte-identical to the tracked files. The figure the
checkpoint quotes, "about USD 2,778 with the camera option", is the seventh row: 58 lines of merchandise,
8 % assumed tax and USD 155.90 of freight.

Where the checkpoint's costing was already careful, I say so here once: it keeps a source and an
availability note for every row, separates listed prices from estimates, carries an adverse scenario,
refuses to drop the holding brakes to reach the target, counts the hand credit only once, and states in
its handoff that no fully costed build within target exists. 55 % of its merchandise (USD 1,336 of 2,427)
is on rows it labels "estimate" itself. My disagreement is with the size of those estimates and with what
is absent, not with the bookkeeping.

### 2.2 Line by line

"Checkpoint each" is the unit price the scripts use in the USD 2,777.56 scenario. "Independent each" is my
low, expected and high unit price for one machine in December 2026. Class `public_listing` means a price
shown on a public page on the date given (not a binding quotation; stock, shipping and duty unverified),
`catalogue_estimate` means a standard class of part with a known price range, `guess` means there is no
drawing, part number or price point. Ten lines are unchanged, 47 are higher and one is lower.

<!-- cost:checkpoint -->
| # | Subsystem | Checkpoint line | Qty | Checkpoint each | Checkpoint extended | Checkpoint basis | Independent each: low / expected / high | Independent extended | Class | Source and date |
|---|---|---|---:|---:|---:|---|---|---:|---|---|
| c01 | wrist and hand | ST3215 12 V serial servo, two per wrist axis and one per jaw | 14 | $20.63 | $288.82 | listed 4+ tier | $20.63 / $26.00 / $30.00 | $364.00 | public_listing | [waveshare.com](https://www.waveshare.com/st3215-servo.htm?sku=22414), 2026-12-13 page fetched |
| c02 | arm structure | 365 mm arm links from 30 x 30 x 2 mm aluminium tube | 4 | $8.00 | $32.00 | estimate | $8.00 / $12.00 / $20.00 | $48.00 | catalogue_estimate |  |
| c03 | wrist and hand | Wrist gears, pins and bearing pairs, per hand | 2 | $34.00 | $68.00 | estimate | $34.00 / $60.00 / $130.00 | $120.00 | guess |  |
| c04 | arm structure | 6 mm aluminium joint plates and bearing supports | 1 | $58.00 | $58.00 | estimate | $58.00 / $80.00 / $160.00 | $80.00 | catalogue_estimate |  |
| c05 | lift | Braked NEMA 23 lift motor 23HS30-5004D-B280 | 2 | $40.90 | $81.80 | listed | $39.22 / $40.90 / $50.00 | $81.80 | public_listing | [omc-stepperonline.com](https://www.omc-stepperonline.com/nema-23-stepper-motor-2-0nm-283-22oz-in-with-24v-4-5w-electromagnetic-brake-23hs30-5004d-b280), 2026-12-13 search-result snippet |
| c06 | lift | 15 mm profiled rail, 2 x 1500 mm with 4 blocks | 1 | $107.90 | $107.90 | listed | $83.00 / $100.00 / $125.00 | $100.00 | public_listing | [newegg.com](https://www.newegg.com/p/34F-00KD-00014), 2026-12-13 search-result snippet |
| c07 | lift | 5M belt, idlers, clamps, 2:1 reduction and output, per lift | 2 | $28.00 | $56.00 | estimate | $28.00 / $50.00 / $85.00 | $100.00 | catalogue_estimate |  |
| c08 | lift | Independent carriage catch (strip, pawl, springs), per lift | 2 | $16.00 | $32.00 | estimate | $15.00 / $25.00 / $50.00 | $50.00 | guess |  |
| c09 | base | 23HE30-2804S open-loop NEMA 23 wheel motors | 2 | $14.09 | $28.18 | supplier direct five-unit price (pooled import) | $14.09 / $19.10 / $26.00 | $38.20 | public_listing | [omc-stepperonline.com](https://www.omc-stepperonline.com/e-series-nema-23-bipolar-1-8deg-1-9nm-269oz-in-2-8a-3-2v-57x57x76mm-4-wires-23he30-2804s), 2026-12-13 search-result snippet |
| c10 | base | DM542T open-loop stepper drivers for lifts and wheels | 4 | $19.02 | $76.08 | supplier direct five-unit price (pooled import) | $19.02 / $24.26 / $32.00 | $97.04 | public_listing | [omc-stepperonline.com](https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t), 2026-12-13 search-result snippet |
| c11 | base | 170 mm wheel, 4:1 reduction, stub axle and bearings, per side | 2 | $34.00 | $68.00 | estimate | $34.00 / $70.00 / $130.00 | $140.00 | catalogue_estimate | [zoro.com](https://zoro.com/service-caster-6-x-2-rubber-tread-on-cast-iron-keyed-drive-wheel-12-bore-scc-rss620-12-kw-2ss/i/G305442632), 2026-12-13 search-result snippet |
| c12 | base | Rear caster and two anti-tip skids | 1 | $22.00 | $22.00 | estimate | $18.00 / $30.00 / $60.00 | $30.00 | catalogue_estimate |  |
| c13 | frame | 2040 extrusion, 5.6 m in cut lengths | 1 | $89.00 | $89.00 | estimate | $89.00 / $115.00 / $170.00 | $115.00 | catalogue_estimate | [rspsupply.com](https://www.rspsupply.com/p-696550-tslots-650046-aluminum-extrusion-per-inch-20mm-x-40mm-clear-must-order-cut-charge-per-piece.aspx), 2026-12-13 search-result snippet |
| c14 | frame | Brackets, fasteners, T-nuts, inserts, standoffs and guards | 1 | $63.00 | $63.00 | estimate | $63.00 / $105.00 / $200.00 | $105.00 | catalogue_estimate |  |
| c15 | frame | PETG filament, 1 kg | 2 | $20.00 | $40.00 | estimate | $14.00 / $20.00 / $28.00 | $40.00 | catalogue_estimate |  |
| c16 | power | Two 12 V 12 Ah AGM batteries | 1 | $54.99 | $54.99 | listed pair | $50.00 / $54.99 / $65.00 | $54.99 | public_listing | [homedepot.com](https://homedepot.com/p/MIGHTY-MAX-BATTERY-ML12-12-12V-12AH-F2-SLA-AGM-DEEP-CYCLE-RECHARGEABLE-BATTERY-2-Pack-MAX3435087/323921405), 2026-12-13 search-result snippet |
| c17 | power | 24 V 2 A AGM charger | 1 | $64.00 | $64.00 | regular list | $35.00 / $64.00 / $70.00 | $64.00 | public_listing | [batterystuff.com](https://www.batterystuff.com/battery-chargers/24-volt/schauer-chargers-24v-2-amp-smart-charger-jac0891-34.html), 2026-12-12 by the checkpoint, not re-opened |
| c18 | power | 24 V to 12 V 25 A converter for the servo bus | 1 | $69.00 | $69.00 | 2026 Q4 USD list | $45.00 / $75.00 / $95.00 | $75.00 | public_listing | [latam.victronenergy.com](https://latam.victronenergy.com/wp-content/uploads/2026/10/Pricelist-Victron-2026-Q4-USD-C.pdf), 2026-12-12 by the checkpoint, not re-opened |
| c19 | power | 5 V logic regulator, brake supply, DC switching and transient clamps | 1 | $28.00 | $28.00 | estimate | $25.00 / $40.00 / $70.00 | $40.00 | catalogue_estimate |  |
| c20 | power | Wire, harness covers, two cable chains, lugs, glands, connectors and strain relief | 1 | $68.00 | $68.00 | estimate | $85.00 / $140.00 / $260.00 | $140.00 | catalogue_estimate |  |
| c21 | safety | Latching emergency-stop button | 2 | $15.50 | $31.00 | listed | $15.50 / $15.50 / $20.00 | $31.00 | public_listing | [automationdirect.com](https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_pushbuttons/gcx3136), 2026-12-13 page fetched |
| c22 | safety | DC contactor with auxiliary contact, reset switch, branch protection and disconnect | 1 | $73.00 | $73.00 | estimate | $55.00 / $85.00 / $140.00 | $85.00 | catalogue_estimate |  |
| c23 | safety | Strip switches, redundant end limits and alarm | 1 | $22.00 | $22.00 | estimate | $15.00 / $30.00 / $60.00 | $30.00 | catalogue_estimate |  |
| c24 | control | ESP32-S3 controller board | 1 | $17.50 | $17.50 | listed | $15.00 / $17.50 / $25.00 | $17.50 | public_listing | [adafruit.com](https://www.adafruit.com/product/5323), 2026-12-12 by the checkpoint, not re-opened |
| c25 | control | Level buffers, watchdog boards and connectors | 1 | $32.00 | $32.00 | estimate | $32.00 / $55.00 / $110.00 | $55.00 | catalogue_estimate |  |
| c26 | control | Magnetic encoder and magnet at each wheel and lift output | 4 | $5.00 | $20.00 | estimate | $4.00 / $7.00 / $15.00 | $28.00 | catalogue_estimate |  |
| c27 | control | 5 kg load cell, one per hand | 2 | $3.95 | $7.90 | listed | $3.95 / $3.95 / $8.00 | $7.90 | public_listing | [adafruit.com](https://www.adafruit.com/product/4541), 2026-12-12 by the checkpoint, not re-opened |
| c28 | control | NAU7802 bridge converter, one per hand | 2 | $5.95 | $11.90 | listed | $5.95 / $5.95 / $8.00 | $11.90 | public_listing | [adafruit.com](https://www.adafruit.com/product/4538), 2026-12-12 by the checkpoint, not re-opened |
| c29 | wrist and hand | Contact switches and pressure strips for two grippers | 1 | $16.00 | $16.00 | estimate | $16.00 / $30.00 / $60.00 | $30.00 | catalogue_estimate |  |
| c30 | fixtures | Tool dock saddles, mop spring, stops and markings | 1 | $21.00 | $21.00 | estimate | $15.00 / $25.00 / $60.00 | $25.00 | guess |  |
| c31 | fixtures | Hygiene sleeves, brush, scrubber, drip tray, hooks and folding mat | 1 | $38.00 | $38.00 | estimate | $30.00 / $45.00 / $90.00 | $45.00 | guess |  |
| c32 | lift | 1.8 kg counterweight, guard, sheave and secondary cable, per lift | 2 | $22.00 | $44.00 | estimate | $22.00 / $30.00 / $60.00 | $60.00 | catalogue_estimate |  |
| c33 | arm drives | 23HE30-2804S open-loop shoulder and elbow motors | 4 | $14.09 | $56.36 | supplier direct five-unit price (pooled import) | $14.09 / $19.10 / $26.00 | $76.40 | public_listing | [omc-stepperonline.com](https://www.omc-stepperonline.com/e-series-nema-23-bipolar-1-8deg-1-9nm-269oz-in-2-8a-3-2v-57x57x76mm-4-wires-23he30-2804s), 2026-12-13 search-result snippet |
| c34 | arm drives | DM542T open-loop drivers for shoulder and elbow | 4 | $19.02 | $76.08 | supplier direct five-unit price (pooled import) | $19.02 / $24.26 / $32.00 | $97.04 | public_listing | [omc-stepperonline.com](https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t), 2026-12-13 search-result snippet |
| c35 | arm drives | Two-stage 10:1 HTD 3M belt reduction, per joint | 4 | $22.00 | $88.00 | estimate | $22.00 / $38.00 / $80.00 | $152.00 | catalogue_estimate | [york-ind.com](https://www.york-ind.com/buy-online/timing-belt-pulleys/3mm-htd-pitch-timing-belt-pulleys/timing-belt-pulley-3mm-htd-pitch-16-grooves-for-15mm-wide-belt-01875-bore-aluminum.html), 2026-12-13 search-result snippet |
| c36 | arm drives | Preloaded spindle and jackshaft with bearings, collars and shims, per joint | 4 | $21.00 | $84.00 | estimate | $21.00 / $35.00 / $70.00 | $140.00 | guess |  |
| c37 | arm drives | Output magnetic encoder and magnet, per joint | 4 | $6.00 | $24.00 | estimate | $4.00 / $7.00 / $15.00 | $28.00 | catalogue_estimate |  |
| c38 | control | Second pulse processor and step buffer | 1 | $18.00 | $18.00 | estimate | $17.50 / $20.00 / $30.00 | $20.00 | catalogue_estimate |  |
| c39 | safety | 24 V holding electromagnet for the hold-open latches | 4 | $6.59 | $26.36 | listing family price | $6.59 / $8.00 / $14.00 | $32.00 | public_listing | [baomain.com](https://baomain.com/products/bm-p-25-20), 2026-12-12 by the checkpoint, not re-opened |
| c40 | safety | Spring-applied tyre brake shoe with lever, pad and switch, per wheel | 2 | $7.00 | $14.00 | estimate | $7.00 / $18.00 / $45.00 | $36.00 | guess |  |
| c41 | safety | Spring-applied pitch holding caliper, per wrist | 2 | $9.00 | $18.00 | estimate | $9.00 / $18.00 / $50.00 | $36.00 | guess |  |
| c42 | wrist and hand | Primary jaw spring | 4 | $4.00 | $16.00 | estimate | $3.00 / $6.00 / $12.00 | $24.00 | catalogue_estimate |  |
| c43 | wrist and hand | Secondary jaw spring | 4 | $4.00 | $16.00 | estimate | $3.00 / $6.00 / $12.00 | $24.00 | catalogue_estimate |  |
| c44 | wrist and hand | Spine and driver plate blanks, per palm | 2 | $6.00 | $12.00 | estimate | $6.00 / $12.00 / $30.00 | $24.00 | catalogue_estimate |  |
| c45 | wrist and hand | Axle, dowels, spacers, retainers and screws, per palm | 2 | $7.00 | $14.00 | estimate | $7.00 / $10.00 / $20.00 | $20.00 | catalogue_estimate |  |
| c46 | wrist and hand | Drum, rack and shoe fabrication, per hand | 2 | $18.00 | $36.00 | estimate | $18.00 / $60.00 / $150.00 | $120.00 | guess |  |
| c47 | wrist and hand | Float end stops, centring springs and sealing, per palm | 2 | $8.00 | $16.00 | estimate | $8.00 / $12.00 / $25.00 | $24.00 | guess |  |
| c48 | wrist and hand | Cast grip material, per hand | 2 | $5.00 | $10.00 | estimate | $5.00 / $12.00 / $20.00 | $24.00 | catalogue_estimate |  |
| c49 | wrist and hand | 100 mm MGN9H rail with carriage | 4 | $14.94 | $59.76 | listed 4+ tier | $10.00 / $15.00 / $33.00 | $60.00 | public_listing | [ebay.com](https://www.ebay.com/itm/397972466757), 2026-12-12 by the checkpoint, not re-opened |
| c50 | wrist and hand | MR126ZZ bearings, pack of ten | 1 | $6.99 | $6.99 | listed | $6.00 / $7.00 / $10.00 | $7.00 | public_listing | [ebay.com](https://www.ebay.com/itm/265863214286), 2026-12-12 by the checkpoint, not re-opened |
| c51 | wrist and hand | VCNT2020 reflective sensor | 25 | $0.49 | $12.37 | listed | $0.45 / $0.49 / $0.70 | $12.37 | public_listing | [digikey.com](https://www.digikey.com/en/products/detail/vishay-semiconductor-opto-division/VCNT2020/7560297), 2026-12-12 by the checkpoint, not re-opened |
| c52 | wrist and hand | STM32G431 reader controller, one per hand | 2 | $7.04 | $14.08 | listed | $6.00 / $7.04 / $9.00 | $14.08 | public_listing | [digikey.com](https://www.digikey.com/en/products/detail/stmicroelectronics/STM32G431CBT6/10231567), 2026-12-12 by the checkpoint, not re-opened |
| c53 | wrist and hand | Sensor boards and host board, per hand | 2 | $6.00 | $12.00 | estimate | $6.00 / $15.00 / $30.00 | $30.00 | catalogue_estimate |  |
| c54 | wrist and hand | Analogue front end and protected interface, per hand | 2 | $9.00 | $18.00 | estimate | $9.00 / $12.00 / $20.00 | $24.00 | catalogue_estimate |  |
| c55 | wrist and hand | Leads, connectors, tabs and optical baffles, per hand | 2 | $4.00 | $8.00 | estimate | $4.00 / $6.00 / $12.00 | $12.00 | catalogue_estimate |  |
| c56 | wrist and hand | Printed readout films, per hand | 2 | $2.00 | $4.00 | estimate | $2.00 / $3.00 / $6.00 | $6.00 | guess |  |
| c57 | frame | Outboard frame: two 105 mm post extensions, 526 mm tie, fittings and loom | 1 | $27.70 | $27.70 | prorated estimate (scripts/view_cost.py base constant 29.91 with tax) | $27.70 / $35.00 / $50.00 | $35.00 | catalogue_estimate |  |
| c58 | sensing | Right-post camera mount: 132 mm riser, printed seat, clamp and restraint | 1 | $10.70 | $10.70 | prorated estimate (scripts/view_cost.py) | $10.70 / $15.00 / $30.00 | $15.00 | catalogue_estimate |  |
| | | **Merchandise** | | | **$2,427.47** | | | **$3,402.22** | | |
| | | Tax at 8 % | | | $194.20 | | | $272.18 | | |
| | | Freight as the checkpoint assumed | | | $155.90 | | | $155.90 | | |
| | | **Total** | | | **$2,777.56** | | | **$3,830.30** | | |
<!-- /cost:checkpoint -->

The right-hand total is before any line the checkpoint omits and uses the checkpoint's freight. With this
review's freight allowance it is configuration R in section 5.

Judgement of each line:

<!-- cost:notes -->
| # | Independent judgement of the checkpoint line |
|---|---|
| c01 | Checkpoint price confirmed: 21.99 single, 20.63 at four or more, duty unpaid, shipped from China. A US reseller lists 28.24 with tariffs included, so the landed expectation is higher than the ledger. |
| c02 | Material is cheap; cut charges and minimum orders dominate. Plausible. |
| c03 | Low. Three module 1 gear pairs (44/36, 44/20, 44/34), shafts and at least six bearings per hand. 34 holds only with printed or the cheapest imported gears; catalogue metal gears are 6 to 15 each. |
| c04 | Low for four joints that each carry about 25 N m of tilting moment; hand drilling to bearing-seat accuracy is the real risk, not the metal. |
| c05 | Careful line: 40.90 single and 39.22 at five, 200 in stock in the search snippet (the page refuses automated fetches). |
| c06 | Careful line. Comparable 2-rail 4-block sets list at 83.22 and 87.99; the checkpoint's 107.90 is inside the range. HSR and HGR families do not interchange, and a 15 mm steel rail weighs about 1.45 kg/m, which the model omits. |
| c07 | Low. About 2.9 m of open belt, a 20 tooth drive pulley, two reduction pulleys with a closed belt, an idler and two clamps. |
| c08 | No mechanism drawing exists; the price is a placeholder for a safety function that must be tested by dropping the carriage. |
| c09 | 14.09 is the direct five-unit price and needs an import; 19.10 is the US-warehouse price. A three-pack listed at 42.27 supports the lower figure. |
| c10 | Listing class confirmed (a marketplace store lists 28.99). The driver has no torque or current output, so none of the simulated current-based contact detection can use it. |
| c11 | Low. Plain 6 inch rubber wheels are 15 to 23, but a keyed drive wheel lists at 179; a hub adapter, a belt stage and two bearings per side do not fit in 34. |
| c12 | Plausible. The skids are in this line but not in the simulated model, whose tipping results use a three-point support. |
| c13 | Material alone agrees (0.35 per inch gives about 77 for 5.6 m); about ten cut charges and oversize parcels for the 1.3 m posts are not in the 89. |
| c14 | Low. About 40 brackets, 150 T-nuts and M3 to M6 screws in several lengths; assortments cost more than counted parts. |
| c15 | Unit price fine. Two kilograms is short once covers, guards, pulleys and reprints are counted (see line n05). |
| c16 | Careful line: 54.99 confirmed for the pair, 8.38 lb each. The energy is the problem, not the price (section 4.5). |
| c17 | List price of a name-brand charger. A full recharge at 2 A takes about seven hours. |
| c18 | Careful choice of a name-brand part from a price list; street price and shipping add a little. |
| c19 | Low once separate brake and logic rails each get protection. |
| c20 | Low, probably by half. 22 motors, 16 axes of feedback and two 1.1 m moving carriages need flex-rated cable, two chains and roughly 60 connector pairs. |
| c21 | Careful line: 15.50, 469 available on the day checked. |
| c22 | Reasonable allowance; a contactor genuinely rated to break 30 A DC is the expensive item. |
| c23 | Covers the end limits and alarm. It does not buy the sprung skirt with 40 mm travel that the safety evidence needs (line n08). |
| c24 | Careful line. |
| c25 | Low: custom boards come in minimum lots of five plus shipping. |
| c26 | Plausible commodity part; alignment hardware is the cost. |
| c27 | Careful line. |
| c28 | Careful line. |
| c29 | Placeholder. The safety evidence relies on these pad strips for its fastest detection (4 ms). |
| c30 | Guess; depends on the owner's actual tools. |
| c31 | Guess. These are assisted-condition fixtures and must be reported as such. |
| c32 | Slightly low; the guard has to enclose 1.13 m of travel (see line n10). |
| c33 | As line c09. |
| c34 | As line c10. |
| c35 | Low. A 15 mm wide 16 tooth pulley lists at 15.65 from an industrial source and about 4.90 in a budget ten-pack; two belts and two alloy pulleys per joint reach 22 only at the cheapest source. Printed 48 and 60 tooth pulleys are unproven at 10 N m. |
| c36 | Low and undrawn. This is the bearing pair that carries the arm; it is needed with either drive. |
| c37 | Plausible. |
| c38 | Plausible. |
| c39 | Family listing price. Four magnets held on continuously are a standing electrical load. |
| c40 | Low for a shop-built mechanism; it is also the only parking brake, which the safety evidence shows is needed on a slope. |
| c41 | Low and undrawn. |
| c42 | Single catalogue springs usually cost more than 4 and carry a minimum order. |
| c43 | As line c42. |
| c44 | Plausible material price; finishing is not priced. |
| c45 | Plausible. |
| c46 | The most under-priced line. The design asks for a 0.05 mm follower gap and plus or minus 25 micrometre seats; 18 is a printed part, a machining service has minimum charges several times that. |
| c47 | Layout open. |
| c48 | Retail packs of casting silicone are larger than 5 per hand. |
| c49 | Marketplace price at the four-unit tier; the distributor alternative in the same ledger is 32.95. |
| c50 | Careful line. |
| c51 | Careful line; distributor price break. |
| c52 | Careful line. |
| c53 | Low for a minimum board lot with shipping. |
| c54 | Plausible. |
| c55 | Plausible. |
| c56 | Near-infrared response of the print is unverified. |
| c57 | Prorated at the same extrusion rate; fine as an increment. |
| c58 | Mount only. The camera, its cable and the computer that reads it are not in the checkpoint total. |
<!-- /cost:notes -->

## 3. What the checkpoint bill does not contain

<!-- cost:added -->
| # | Subsystem | Line not in the checkpoint bill | Qty A | Qty B | Qty C | Each: low / expected / high | Class | Source and date | Note |
|---|---|---|---:|---:|---:|---|---|---|---|
| n01 | arm drives | Closed-loop NEMA 23 kit: 2.0 N m motor with encoder, CL57T driver and cables | 0 | 0 | 0 | $81.00 / $88.46 / $105.00 | public_listing | [omc-stepperonline.com](https://www.omc-stepperonline.com/ts-series-1-axis-2-0nm-283-28oz-in-nema-23-closed-loop-stepper-kit-w-2m-cable-1-clts20), 2026-12-13 search-result snippet | Option, in no total. Would replace a 23HE30 and a DM542T (43.36 together) on a wheel, shoulder or elbow axis: about 45 more per axis. Removes silent step loss and idles at reduced current; it still gives no torque signal. |
| n02 | lift | Closed-loop NEMA 23 with holding brake and driver, per lift | 0 | 0 | 0 | $105.00 / $130.00 / $170.00 | guess |  | No price point found for the braked closed-loop pairing; bracketed from the braked motor (40.90), the closed-loop kit (88.46) and a separate driver (about 54). Option, in no total. |
| n03 | arm drives | Geared CAN joint actuator, 9 N m rated, 27 N m peak, dual encoder (DM-J4340 class) | 0 | 0 | 4 | $175.00 / $205.00 / $240.00 | public_listing | [seeedstudio.com](https://www.seeedstudio.com/DM4340P-Actuator-p-6663.html), 2026-12-13 page fetched | 175 before shipping and duties on the page fetched; another US storefront lists 215. Replaces motor, driver, two-stage belt and output encoder at shoulder and elbow, gives a torque signal and removes about 0.9 kg per joint. |
| n04 | control | USB-CAN adapter, CAN wiring and termination | 0 | 0 | 1 | $15.00 / $25.00 / $45.00 | catalogue_estimate |  | Needed only with CAN joints. |
| n05 | frame | Additional PETG for covers, guards, fenders, bumper carrier and reprints, 1 kg | 2 | 3 | 3 | $14.00 / $20.00 / $28.00 | catalogue_estimate |  | The checkpoint's 2 kg covers the hands and brackets only. |
| n06 | frame | Deck plates and base panels (3 mm aluminium or equivalent, cut) | 1 | 1 | 1 | $25.00 / $45.00 / $90.00 | catalogue_estimate |  | The bill has extrusion and brackets but nothing to mount batteries, drivers and motors on. |
| n07 | frame | Stiffer post section and brace in place of 2040, per mast | 1 | 2 | 2 | $18.00 / $30.00 / $55.00 | catalogue_estimate |  | A 1.27 m 2040 post bends several millimetres at the hand under the arm's own moment (section 4.2). |
| n08 | safety | Sprung bumper skirt: carrier, springs, 40 mm travel, six switches, foam face | 1 | 1 | 1 | $40.00 / $60.00 / $120.00 | guess | [vxb.com](https://vxb.com/products/10-pack-micro-limit-switch-kw12-3-with-roller-leve), 2026-12-13 search-result snippet | From fxsafety01 (class M). Shop-built; switches are 9 to 20 per ten. A commercial sensing edge was not priced by any public page I could read and would cost more. |
| n09 | safety | Soft arm covers: 15 to 20 mm foam with wipeable skin, per arm | 1 | 2 | 2 | $12.00 / $20.00 / $40.00 | catalogue_estimate | [walmart.com](https://www.walmart.com/ip/15822908143), 2026-12-13 search-result snippet | From fxsafety01. A 20 mm foam sheet of 0.35 m2 lists at 25.49; skin and adhesive added. |
| n10 | safety | Carriage and counterweight guards over the full lift travel, per mast | 1 | 2 | 2 | $15.00 / $25.00 / $60.00 | guess |  | From fxsafety01: closes the 6, 13, 15 and 17 mm gaps. Bellows or telescoping covers are the high case. |
| n11 | safety | Wheel fenders, caster cage and padded shoulder stops | 1 | 1 | 1 | $12.00 / $20.00 / $40.00 | guess |  | From fxsafety01. Printed parts and pads. |
| n12 | safety | Remote stop: radio relay in series with the stop chain, with a mast-top button | 1 | 1 | 1 | $15.00 / $35.00 / $120.00 | guess |  | From fxsafety01. A hobby radio relay is not a rated safety device; a rated wireless stop costs several hundred dollars and is the high case only in part. |
| n13 | safety | Four corner anti-tip skids on brackets with 5 mm floor clearance | 1 | 1 | 1 | $8.00 / $15.00 / $35.00 | guess |  | Desk statics: rear corner skids raise the sideways force to tip the stowed robot from about 59 N to about 99 N. Not simulated. |
| n31 | safety | Ballast for the one-arm stage: about 8 kg of steel plate on the empty side of the deck | 1 | 0 | 0 | $10.00 / $20.00 / $45.00 | guess |  | Desk statics: with one arm and no ballast the stowed robot tips sideways at about 21 N at the hand; with 8 kg on the empty side about 42 N, with rear corner skids as well about 79 N. Not simulated. |
| n14 | power | Fuse block, fuses, bus bars, battery leads and charge connector | 1 | 1 | 1 | $20.00 / $35.00 / $70.00 | catalogue_estimate |  | Power distribution is only a phrase in two checkpoint lines. |
| n15 | power | 24 V 25 Ah lithium iron phosphate battery with internal protection | 0 | 0 | 1 | $190.00 / $230.00 / $370.00 | public_listing | [litime.com](https://www.litime.com/collections/24v-batteries), 2026-12-13 search-result snippet | 189.99 on promotion against 279.99 regular for a 24 V 25 Ah pack; a 24 V 20 Ah pack of another brand lists at 369.99. Replaces the AGM pair in C. |
| n16 | power | 29.2 V 5 to 10 A lithium iron phosphate charger | 0 | 0 | 1 | $30.00 / $55.00 / $90.00 | catalogue_estimate |  | No clean price point found; class estimate. |
| n17 | sensing | On-board relay computer for the camera: small single-board computer, storage, 5 V 5 A supply, case | 1 | 1 | 1 | $95.00 / $115.00 / $190.00 | public_listing | [pishop.us](https://www.pishop.us/product/raspberry-pi-4-model-b-1gb/), 2026-12-12 by the checkpoint, not re-opened | The checkpoint's own conditional list (35 + 19.95 + 32.95 + 8 + 12). Without it the camera needs a cable to the laptop. Memory prices rose sharply in 2026; a board with more memory is the high case. |
| n18 | sensing | Camera, data and network cables with strain relief, calibration target | 1 | 1 | 1 | $12.00 / $25.00 / $50.00 | catalogue_estimate |  | Not in the checkpoint. |
| n19 | sensing | Second depth camera for the hand or low view (stereo depth class) | 0 | 0 | 1 | $240.00 / $269.00 / $335.00 | public_listing | [robotshop.com](https://www.robotshop.com/products/orbbec-gemini-2-3d-camera), 2026-12-13 search-result snippet | 240 before duties at one storefront, 269 with tariffs at another, 335 at a third. Only in C. |
| n20 | sensing | Mount, cable and restraint for the second camera | 0 | 0 | 1 | $10.00 / $15.00 / $30.00 | catalogue_estimate |  | Only in C. |
| n21 | control | Inertial sensor for tilt and slope | 1 | 1 | 1 | $6.00 / $12.00 / $25.00 | catalogue_estimate |  | Cheap direct signal for tipping and slope, not in the checkpoint. |
| n22 | spares | Spare ST3215 servo | 1 | 2 | 2 | $20.63 / $26.00 / $30.00 | public_listing | [waveshare.com](https://www.waveshare.com/st3215-servo.htm?sku=22414), 2026-12-13 page fetched | Nylon-case servos at their torque limit are consumables. |
| n23 | spares | Spare belts, pads, fuses and switches | 1 | 1 | 1 | $20.00 / $35.00 / $70.00 | catalogue_estimate |  | The checkpoint lists these as optional separate expenses. |
| n24 | allowance | Assembly consumables: thread locker, grease, ferrules, heat shrink, solder, ties | 1 | 1 | 1 | $20.00 / $35.00 / $60.00 | catalogue_estimate |  | Needed even with a full tool set. |
| n25 | allowance | First-build rework: reprints, wrong or damaged parts, second attempts at shop-built mechanisms | 1 | 0 | 0 | $60.00 / $150.00 / $350.00 | guess |  | Judgement, roughly 5 % of merchandise for the one-arm stage. |
| n26 | allowance | First-build rework for the two-arm machine | 0 | 1 | 0 | $80.00 / $200.00 / $450.00 | guess |  | Judgement, roughly 5 % of merchandise. |
| n27 | allowance | First-build rework for the two-arm machine with CAN joints | 0 | 0 | 1 | $90.00 / $230.00 / $500.00 | guess |  | Judgement, roughly 5 % of merchandise. |
| n28 | logistics | Freight for about a dozen orders and duties not already in unit prices, one-arm stage | 1 | 0 | 0 | $120.00 / $180.00 / $320.00 | guess |  | The checkpoint allows 125 to 156. Oversize posts, batteries and several small orders make that the low case. |
| n29 | logistics | Freight and duties not already in unit prices, two-arm machine | 0 | 1 | 0 | $140.00 / $220.00 / $380.00 | guess |  | As n28. |
| n30 | logistics | Freight and duties not already in unit prices, two-arm machine with CAN joints | 0 | 0 | 1 | $150.00 / $240.00 / $420.00 | guess |  | As n28, plus actuators shipped from abroad. |
<!-- /cost:added -->

Lines n01 and n02 are priced options and are in no total. How the items named in the brief for this review
are treated:

| Item | Treatment |
|---|---|
| Fasteners | Present in the checkpoint (c14) and low; repriced, not added twice. |
| Wiring and connectors | Present (c20) and low, probably by half; repriced. Camera and data cables added (n18). |
| Power distribution | Two checkpoint lines mention it (c19, c22); fuse block, bus bars, leads and charge connector added (n14). |
| Emergency stop | Present and carefully priced (c21, c22). A remote stop is added (n12); a hobby radio relay is not a rated safety device. |
| Charger | Present (c17). A lithium charger is priced for configuration C (n16). |
| Covers | Absent. Base panels (n06), extra filament (n05), arm covers (n09) and lift guards (n10) added. |
| Shipping | The checkpoint allows 125 to 156; I expect 180 to 240 (n28 to n30) because of oversize posts, a battery, about a dozen orders and duties that are no longer waived for small parcels. |
| Tools | Not in any total: the owner's brief supplies tools and printer access. If they are not owned, allow roughly 80 to 250 for a crimper and ferrule kit, taps and drills for M3 to M5, a hand rivet nut or insert tool, a multimeter, a luggage scale and a dial indicator (guess). Consumables are in the total (n24). |
| Spares | Absent from the checkpoint total (it lists them as optional). Added (n22, n23). |
| Safety measures of fxsafety01 | The evidence file estimates 2.6 kg and USD 250. Itemised here (n08 to n12) at USD 205 for two arms. The evidence file's figure also holds about 60 for a lift holding brake, which the checkpoint bill already contains as braked lift motors and a carriage catch; its statement that no lift brake exists is true of the simulated model, not of the bill. Corner skids (n13) and one-arm ballast (n31) are additions of this review. |
| Depth camera | Supplied by the owner under the brief, so not in the totals. Its model, field of view and interface are unknown to the project. Replacement value of this class of camera: about 240 to 390 by public listings. The mount is in the checkpoint (c58). |
| Computing needed to plan | All planning and perception run on the owner's laptop, off the robot, over a radio link. Not in the totals. The robot cannot work when the laptop is off, asleep or out of range. To read the camera without a cable the robot needs an on-board relay computer (n17), which the checkpoint prices only as a conditional option. An on-board computer able to plan would cost about 240 to 400 by 2026 listings (memory prices rose sharply this year) and is in no configuration here. |

## 4. Buildability review

### 4.1 Subsystem by subsystem

| Subsystem | What the simulated model draws | What cannot be built as drawn, or is not specified | Process, tolerance and assembly risk |
|---|---|---|---|
| Chassis | One 492 x 360 x 140 mm box carrying 29.2 kg (57 % of the machine) as a single lump; 83 mm ground clearance | No deck, no layout of batteries, eight drivers, two wheel motors and two lift motors; no panels | Extrusion frame with cut plates, hand tools. Low risk once a layout exists; the layout decides whether the modelled mass and centre of mass are reachable |
| Wheels | Two 85 mm spheres that overlap the chassis box and lead it by 14 mm; a frictionless sphere as caster | No wheel well, no fender, no 4:1 reduction, no axle; a real 50 mm wide tyre sits outside the 360 mm box, so the machine is about 0.50 m wide at the wheels before the bumper. The two anti-tip skids in the bill are not in the model | Belt stage and stub axle are shop-built. A stepper wheel drive is audible and stalls rather than slips on a threshold |
| Bumper | None | The safety evidence needs a sprung skirt with about 40 mm travel, 5 N/mm and a switch within 3 mm, reaching to 15 mm above the floor | Shop-built from printed carriers, springs and microswitches. Travel and stiffness must be measured; without the stop function the skirt alone does not meet the small-body target at any tested speed |
| Masts and lifts | Rigid 54 x 52 mm posts of 1.53 kg; carriage gaps of 6, 13, 15 and 17 mm; counterweight ending 50 mm above the floor | Belt path, top pulley, motor position, cable chain for 1.13 m of travel and the catch are undrawn. A 15 mm steel rail weighs about 1.45 kg/m, so each real mast is near 3.4 kg. A single 2040 post is not rigid (4.2). Every gap listed is a finger, paw or tail trap | Rail must be straight and parallel to the post within a few tenths of a millimetre over 1.27 m or the blocks bind. The brake is on the motor: a broken belt drops the carriage unless the separate catch works |
| Shoulder and elbow | A 60 x 80 x 124 mm carriage block and a 52 mm capsule; play of 3.5 mrad | Neither NEMA 23 motor (57 x 57 x 76 mm, about 1.1 kg) nor the 48 and 60 tooth pulleys (a 60 tooth 3M pulley is 57 mm across before its flanges) are in the collision geometry. The planner works with 4 to 8 mm clearances around a package that will be wider than drawn. The bearing pair that carries about 25 N m of tilting moment is one undrawn line | Printed large pulleys at 10 N m, belt tension and bearing seats in hand-drilled 6 mm plate are the main mechanical risk of the build |
| Wrist | Three geared axes, two servos each | The pitch axis is short of torque for the selected mop motions (5.335 N m requested, 4.927 installed, checkpoint evidence) and is speed-limited by voltage. Real mass of seven servos, gears, rails and plates is likely 0.3 to 0.5 kg above the modelled 1.05 kg per hand | Module 1 gears at 32 to 40 mm centre distance; backlash and load sharing between paired servos are untested |
| Hand | 160 mm palm, 104 mm pads, spring stage, 2 mm nose radius | 0.05 mm follower gap and plus or minus 25 micrometre seats cannot be printed; the encoder magnet conflicts with the shaft (checkpoint note); nothing is sealed against water; the nose fails the pressure target on a small finger in the fault case | Needs a machine shop or a simpler design. This line of work has already found the hand too wide for cluttered shelves |
| Electrical | Not modelled | No wiring diagram, no connector list, no fuse coordination. Four hold-open magnets, two lift brakes and a contactor are a standing load | Flex-rated cable through two chains; the stop chain must work with the laptop and network absent |
| Sensing and computing | One camera on the right post, 1.475 m high | Camera model unknown; no on-board reader in the base bill; 31 Mbit/s uncompressed depth stream needs a tested link | Calibration of camera to chassis must survive post flex |

### 4.2 Structure: the posts bend more than the planner's clearances

Desk calculation, assumptions stated so they can be corrected. Arm straight ahead: the moving masses of
the model outboard of the carriage (1.93, 0.70 and 1.05 kg at about 0.18, 0.55 and 0.80 m) put about
15.5 N m on the post; a 0.6 kg article at 0.85 m adds 5 N m and a 1.5 kg article 12.5 N m. For an
aluminium 2040 section I take second moments of area of about 4.5 cm4 about the strong axis and 1.3 cm4
about the weak axis (typical catalogue values, to be checked against the supplier's sheet), a free post
length of 1.1 m to a carriage at the top, and no help from the rail.

| Load | Post slope, strong axis | Hand droop at 0.85 m | Post slope, weak axis | Hand droop at 0.85 m |
|---|---:|---:|---:|---:|
| Arm with 0.6 kg | 7 mrad | 6 mm | 25 mrad | 21 mm |
| Arm with 1.5 kg | 10 mrad | 8 mm | 34 mrad | 29 mm |

The bolted steel rail will stiffen the post by an unknown factor, perhaps two. Even so the droop is of the
order of, or larger than, the 2.5 to 8 mm clearances the planner works with, and it changes with carriage
height and payload, so it cannot simply be calibrated out. Either a stiffer post section with a brace
(line n07) or a measured deflection table is needed before any plan from the simulation is trusted on
hardware. The model's posts are rigid.

### 4.3 Mass budget against the 51 kg model

There is no itemised mass budget for the whole machine in the repository (the hand has one). Bottom-up
estimate for configuration B from catalogue masses; every figure is an estimate.

| Group | Model, kg | Bottom-up estimate, kg | Basis |
|---|---:|---:|---|
| Chassis lump | 29.18 | 27.68 | frame 2.1, deck plates 2.9, brackets 1.0, wheel motors 2.3, reductions and axles 1.0, AGM batteries 7.6 (8.38 lb each by listing), eight drivers 2.2, converter, contactor and fuses 1.0, wiring 1.5, electronics 0.4, braked lift motors and reductions 3.6, panels 1.0, bumper and fenders 1.1 |
| Wheels and caster | 2.80 | 2.80 | as modelled |
| Two masts and tie | 3.74 | 7.48 | post 1.08, rail 1.83, belt, pulleys and guard 0.5, per mast |
| Two carriages | 4.36 | 4.36 | plate, two blocks, shoulder motor and reduction |
| Two upper arms | 3.86 | 3.86 | tube, elbow motor and reduction |
| Two forearms | 1.40 | 1.40 | as modelled |
| Two wrists and hands | 2.11 | 2.91 | seven servos at 89 g, gears, rails, plates, pads |
| Two counterweights | 3.60 | 3.60 | 36 x 36 x 180 mm of steel is 1.8 kg, consistent with the drawing |
| Covers, guards, camera, relay computer | 0 | 1.18 | safety evidence and this review |
| **Total** | **51.05** | **55.27** | |

The total is close to the model, which is to the checkpoint's credit, but 3.8 kg of it moves from the deck
to the posts and the centre of mass of the stowed machine rises from 0.43 m to about 0.48 m. Configuration
C is about 49 kg (battery 2.9 kg lighter, four joints about 0.85 kg lighter each). The one-arm stage is
about 42 kg before ballast.

### 4.4 Tipping

The first three rows of the table repeat the class M statics of `fxsafety01` (the desk calculation
reproduces them); the others apply the bottom-up masses. Forces are horizontal forces at the hand that
start a rigid tip on a level floor unless noted.

| Case | Mass, kg | Stowed, sideways | Hand at 1.3 m, forward | Hand at 1.3 m, forward, 5 degree downhill |
|---|---:|---:|---:|---:|
| Model (fxsafety01, class M statics) | 51.1 | 57 N | 53 N | 38 N |
| B, bottom-up masses | 55.3 | 61 N | 54 N | 36 N |
| B with rear corner skids (n13) | 55.3 | 102 N | 54 N | 36 N |
| C, bottom-up masses | 49.0 | 53 N | 48 N | 33 N |
| C with rear corner skids | 49.0 | 90 N | 48 N | 33 N |
| One arm, no ballast | 41.9 | 21 N toward the arm | 42 N | not computed |
| One arm, 8 kg ballast on the empty side (n31) | 49.9 | 42 N | 53 N | not computed |
| One arm, ballast and rear corner skids | 49.9 | 79 N | 53 N | not computed |

Reading: the real machine tips about as easily as the model, which is to say easily. A push of 50 to 60 N
at a raised hand, or a snagged tool, overturns a 50 kg machine on a three-point support 0.43 m wide.
Rear corner skids nearly double the sideways figure for about USD 15; nothing cheap helps the forward
case, which needs the drive axle further forward, a rule that keeps the carriages low while driving (the
safety evidence already recommends it), or more mass low and to the rear. The one-arm stage must not be
built without ballast on the empty side. The one-arm rows use the model's masses, not the bottom-up ones. None of the skid, ballast or one-arm cases
has been simulated.

### 4.5 Power and battery

No measured or simulated energy figure exists; the checkpoint says so. Desk estimate for a working
two-arm machine:

| Load | Average while working | Basis |
|---|---:|---|
| Eight open-loop steppers and drivers | 30 to 100 W | 2.8 A, 1.14 ohm: 8.9 W of copper loss per motor at rated current plus about 3 W per driver; a quarter of the copper loss with the driver's idle-current reduction. Open-loop drivers draw this whether or not the joint is loaded |
| Fourteen bus servos | 25 to 60 W | 12 V; the checkpoint's model shows up to 9.4 A summed across wrist motors in bursts and under 0.9 A continuous per motor |
| Lift brakes, four hold-open magnets, contactor | 20 to 30 W | 4.5 W per brake by listing; magnet and contactor coils are estimates |
| Electronics, relay computer, camera, converter loss | 15 to 25 W | estimate |
| **Sum** | **about 90 to 215 W** | |

The AGM pair is 288 Wh at the 20 hour rate. At a one to three hour rate and with a depth of discharge
that gives the battery a useful life, I would count on 100 to 150 Wh: **roughly half an hour to an hour
and a half of work**, then about seven hours on the 2 A charger. Peak currents of 15 to 20 A will pull a
12 Ah AGM string well below 24 V, which matters because the wrist axes are already voltage-limited in the
checkpoint's own evidence. The 24 V 25 Ah lithium iron phosphate pack of configuration C stores 640 Wh,
of which about 575 Wh is usable, is rated for 50 A continuous by its listing and is about 2.9 kg lighter:
about three to six hours at the same loads for about USD 179 more with tax. Either battery makes the machine
tippier if it is not mounted low.

### 4.6 Are open-loop steppers and paired hobby servos credible?

**Open-loop steppers.** The checkpoint does not run them blind: it puts a magnetic encoder on the output
of every stepper axis, derates torque to about 40 % of holding torque and uses a braked motor, a
counterweight and a separate catch on each lift. That is a credible low-cost choice for position. What it
cannot do is anything that needs a torque signal or a torque limit that changes at run time. The DM542T
sets current with switches and reports nothing. The class M safety evidence of this line detects most
arm and base contacts first from "drive effort", and three of its software measures are limits on wheel
torque, lift down-force and jaw force. With these drivers the wheel and lift limits can only be fixed
current settings, and the effort signals do not exist; detection falls back on encoder following error,
the pad strips and the bumper switch, which the same evidence shows to be later (following error) or
local (strips, bumper).

**Closed-loop stepper kits** (line n01: USD 88.46 against 43.36 for motor and driver, so about USD 45
more per axis and about USD 400 for eight axes with braked lift versions) stop silent step loss and run
cooler and quieter. They still accept only step and direction and still report no torque. I would not
spend the first USD 400 of an overrun on them. The architecture note of this line called closed-loop
drivers cost-neutral; by these listings they are not.

**Geared CAN actuators at shoulder and elbow** (line n03) are the option that changes what the machine
can do: they report torque, are back-drivable, remove four shop-built two-stage belt reductions and take
about 0.85 kg off each joint. The checkpoint priced this at USD 337.56 more; with realistic prices for the
belt parts it replaces and a landed price of about USD 205 per actuator I get USD 509 more with tax. The
actuator's own bearing must not carry the arm, so the support bearings stay in the bill (c36), which the
checkpoint's CAN case omitted. The integrated machine has been simulated only with the belt drive.

**Paired hobby servos at the wrist.** There is published precedent for pairing this servo on one axis, and
at USD 21 to 28 each nothing else is close in price. The evidence against is the checkpoint's own: the
pitch pair is short of torque on mop motions and has 0.54 % of joint capacity left on one vacuum case in
an ideal loop, before load-sharing error between the two servos. "One larger servo per axis" is not
cost-neutral either:

| Wrist axis drive | Stall torque | Listed price per axis | Note |
|---|---:|---:|---|
| Two ST3215 (checkpoint) | 2 x 30 kg cm | 41 to 56 | nylon case, load sharing untested |
| One ST3235 | 30 kg cm | 42 to 62 | aluminium case, half the torque of the pair |
| One STS3250 | 50 kg cm (16 rated) | 97 to 125 | 0.8 of the pair, out of stock at two of three sellers |
| One small CAN actuator (3 N m rated, 7 peak) | not comparable | 125 to 155 | about 300 g at the wrist, torque signal |

My judgement: keep the pairs on yaw and roll, where loads are low; treat the pitch axis as unresolved;
bench-test one pitch pair against a load cell before buying fourteen servos, as the checkpoint itself
recommends. A single stronger pitch drive would add roughly USD 140 to 230 for both hands and is in no
configuration because no simulation of it exists.

## 5. Options

R is the checkpoint's 58 lines at independent prices with this review's freight allowance, for comparison
only. A, B and C are complete machines: they contain every line of sections 2 and 3 that applies.

- **A · one arm, first stage (cheapest credible).** Full base and frame for two arms; one mast, lift, arm,
  wrist and hand; open-loop drives as the checkpoint specified; AGM battery; ballast on the empty side;
  all safety hardware; relay computer; spares and rework allowance.
- **B · two arms, complete (the machine the chores need).** A plus the second mast, lift, arm, wrist and
  hand. This is the checkpoint machine with nothing left out.
- **C · B with a modest further overrun.** Lithium battery, CAN joints at shoulder and elbow, second
  depth camera.

<!-- cost:options -->
| | R · checkpoint bill, repriced | A · one arm, first stage | B · two arms, complete | C · two arms, CAN joints, lithium battery, second camera |
|---|---:|---:|---:|---:|
| Lines with a quantity | 59 | 77 | 76 | 75 |
| Merchandise, expected | $3,402.22 | $3,051.46 | $4,296.22 | $5,247.79 |
| of which assembly consumables and first-build rework | $0.00 | $185.00 | $235.00 | $265.00 |
| Tax at 8 %, expected | $272.18 | $244.12 | $343.70 | $419.82 |
| Freight and duty allowance, expected | $220.00 | $180.00 | $220.00 | $240.00 |
| **Total, low** | **$2,571.37** | **$2,241.22** | **$3,139.73** | **$4,074.28** |
| **Total, expected** | **$3,894.40** | **$3,475.58** | **$4,859.92** | **$5,907.61** |
| **Total, high** | **$6,693.14** | **$6,177.49** | **$8,609.06** | **$9,840.30** |
| Expected total against USD 2,500 | +1,394.40 | +975.58 | +2,359.92 | +3,407.61 |
| Band if line errors were independent | -$246.01 / +$513.55 | -$204.83 / +$444.02 | -$286.86 / +$612.27 | -$322.36 / +$641.48 |
| Expected merchandise and freight from class public_listing | $1,242.22 | $988.46 | $1,409.22 | $2,435.79 |
| Expected merchandise and freight from class catalogue_estimate | $1,558.00 | $1,384.00 | $1,905.00 | $1,800.00 |
| Expected merchandise and freight from class guess | $822.00 | $859.00 | $1,202.00 | $1,252.00 |
<!-- /cost:options -->

<!-- cost:subsystems -->
| Subsystem, expected, before tax | R | A | B | C |
|---|---:|---:|---:|---:|
| wrist and hand | $939.45 | $473.47 | $939.45 | $939.45 |
| arm structure | $128.00 | $64.00 | $128.00 | $128.00 |
| lift | $391.80 | $245.90 | $391.80 | $391.80 |
| base | $305.24 | $280.98 | $305.24 | $305.24 |
| frame | $295.00 | $348.00 | $460.00 | $460.00 |
| power | $373.99 | $366.99 | $408.99 | $575.00 |
| safety | $250.00 | $419.00 | $470.00 | $470.00 |
| control | $140.30 | $135.40 | $152.30 | $157.30 |
| fixtures | $70.00 | $70.00 | $70.00 | $70.00 |
| arm drives | $493.44 | $246.72 | $493.44 | $960.00 |
| sensing | $15.00 | $155.00 | $155.00 | $439.00 |
| spares | $0.00 | $61.00 | $87.00 | $87.00 |
| allowance | $0.00 | $185.00 | $235.00 | $265.00 |
| logistics | $220.00 | $180.00 | $220.00 | $240.00 |
| **Sum** | **$3,622.22** | **$3,231.46** | **$4,516.22** | **$5,487.79** |
<!-- /cost:subsystems -->

Steps between the configurations:

<!-- cost:increments -->
| Step | From | To | Lines that change | Expected change with tax | Why |
|---|---|---|---|---:|---|
| Lithium iron phosphate battery and charger in place of the AGM pair | B | C | c16, c17, n15, n16 | +179.29 | about four times the usable energy, 3 kg lighter, less voltage sag; first in priority |
| Geared CAN actuators at shoulder and elbow in place of stepper, driver, two belt stages and output encoder | B | C | c33, c34, c35, c37, c38, n03, n04 | +509.28 | the only drive here that reports torque, which the simulated contact detection assumes; removes four shop-built reductions and about 0.9 kg per joint |
| Second depth camera with mount | B | C | n19, n20 | +306.72 | a single mast camera is likely to be blocked by the arm and hand at the moment of grasp; the need is unproven because no class A run exists |
| Larger rework and freight allowance that goes with the above | B | C | n26, n27, n29, n30 | +52.40 | more imported value |
| Second arm, lift, wrist and hand with their share of frame, wiring, guards, spares, rework and freight | A | B | 48 lines | +1,384.34 | everything that needs two hands |
<!-- /cost:increments -->

How far the one-arm stage can be pushed toward USD 2,500, and what each cut gives up. I do not offer any
cut of the bumper, guards, covers, brakes, stop chain or ballast.

<!-- cost:cuts -->
| Cut from A | Lines | Expected saving with tax | Expected total after this and the cuts above | What it gives up |
|---|---|---:|---:|---|
| none | | | $3,475.58 | |
| Plain jaw without the spring stage and the optical readout | c42, c43, c47, c51, c52, c53, c54, c55, c56 | $92.31 | $3,383.27 | the simulated grip regulation (series spring, 31.5 N limit, readout) no longer describes the hand; force is limited by servo current alone |
| No tool docks and no hygiene fixtures | c30, c31 | $75.60 | $3,307.67 | tools are taken from wherever they stand; every assisted-condition result of the checkpoint stops applying |
| Camera on a cable to the laptop, no on-board computer | n17 | $124.20 | $3,183.47 | no camera-guided travel between rooms |
| No spares and no rework allowance | n22, n23, n25 | $227.88 | $2,955.59 | the first failed servo or wrong part stops the project until a new order arrives; the money is usually spent anyway |
<!-- /cost:cuts -->

Even with all four cuts the expected total stays above USD 2,900. The last cut is not a design choice; it
only moves spending out of the estimate.

### 5.1 What each configuration does and does not support

"Parts provided" means the configuration contains the hardware the capability needs. It does not mean the
capability has been shown. The right-hand column states the only evidence that exists. All G7 figures
quoted in this project's other files are development results in simulation with known scene geometry.

| Household capability | A · one arm | B · two arms | C · B plus upgrades | Evidence today |
|---|---|---|---|---|
| Fetch and place rigid articles on counters and shelves | Parts provided | Parts provided | Parts provided | M and E simulation of the two-arm machine only, development data. The one-arm machine with ballast has not been simulated. A: none. P: none |
| Cupboards and drawers | Parts provided, one hand must both open and fetch in sequence | Parts provided | Parts provided | Simulation work in progress in this line; no result claimed here. P: none |
| Small, thin, irregular objects | Parts provided, limited by the 104 mm pads | Same | Same | Simulation only. The hand is too wide beside neighbouring objects in the simulated homes |
| Owner's vacuum and flat mop | Not supported: two grips on a handle need two hands | Parts provided, wrist pitch short of torque for the selected mop motions in the checkpoint's own simulation | Same wrist, same limit | Fixture-assisted single-station simulations by the checkpoint; nothing on the integrated machine. P: none |
| Surface scrubbing and wiping | Parts provided | Parts provided | Parts provided | The frozen scrubber task scores 0/100 because of its sponge model; new work in progress. P: none |
| Dishwasher loading and unloading, dry or drained articles | Partly: door, rack and article one after another | Parts provided | Parts provided | Simulation of single placements only |
| Washing dishes in water | Not supported in any configuration: servos, readout boards and wiring in the hand are unsealed and no water protection is designed or priced | Not supported | Not supported | No water model and no sealing design |
| Two-arm coordination and handover | Not supported | Parts provided | Parts provided | Simulation work in progress; no result claimed here |
| Laundry: separate, spread, fold, stack | Not supported | Parts provided, capability unknown | Same | None. No cloth model has passed this line's acceptance gates and the moving robot has never folded anything in simulation |
| Failure detection and recovery | Encoders, pad strips, bumper switch, tilt sensor. No joint torque signal | Same | Adds a torque signal at shoulder and elbow | Class M detection study assumed an effort signal that A and B do not have. The protective stop is not yet part of the controller |
| Safety around people and pets | Bumper skirt with stop, covers, guards, fenders, brakes, stop chain. Wheel and lift force limits only as fixed driver settings | Same | Same for wheels and lifts; arm contacts can be sensed by torque | Class M only, with limit values quoted from memory and half-scale targets for children and animals that are judgement. No certification, no physical test |
| Passing an interior doorway | Travel pose about 0.60 m wide exists kinematically; covers and bumper add a few centimetres | Same | Same | Kinematic result only; no traverse simulated |
| Working from the camera, between rooms | One mast camera through the relay computer; laptop must stay in radio range | Same | Second camera | Checkpoint: 75 camera-guided development scenes. This line: no class A run |

## 6. Uncertainty

Low, expected and high totals per configuration are in the options table of section 5. The unknowns that
move the total most, ranked by the spread between low and high in configuration B:

<!-- cost:unknowns -->
| Rank | Unknown | Lines | High minus low in A | High minus low in B | High minus low in C | What settles it |
|---|---|---|---:|---:|---:|---|
| 1 | First-build rework and shop-built safety mechanisms (catch, brake shoes, calipers, bumper) | n25, n26, n27, c08, c40, c41, n08, n10 | $567.00 | $768.00 | $808.00 | drawings and one prototype of each mechanism |
| 2 | Shoulder and elbow drive: belt-reduced stepper against geared CAN actuator, and its landed price | c33, c34, c35, c36, c37, n03, n04 | $285.78 | $571.56 | $486.00 | one joint built and loaded on a bench; a delivered quotation for four actuators |
| 3 | Precision hand: wrist gears and the drum, rack and readout parts | c03, c46, c53, c29 | $274.00 | $548.00 | $548.00 | a shop quotation at the drawn tolerances, or a simpler jaw that passes the same simulated tasks |
| 4 | Wiring, connectors, fasteners and brackets (counted, not guessed) | c20, c14, c25, n14 | $366.95 | $440.00 | $440.00 | a wiring diagram and a fastener schedule from CAD |
| 5 | Freight, import duties and the tariff regime on servos and actuators | n28, n29, n30, c01, n22 | $274.96 | $389.92 | $419.92 | a consolidated delivered quotation; duty treatment at the time of order |
| 6 | Sensing and on-board computing beyond the owner's camera and laptop | n17, n18, n19, n20 | $133.00 | $133.00 | $248.00 | a camera-guided run (class A) showing whether one mast camera is enough |
| 7 | Battery chemistry and charger | n15, n16, c16, c17 | $50.00 | $50.00 | $240.00 | a measured power draw over one chore |
<!-- /cost:unknowns -->

The first five are the ones to resolve before any order. Three things outside the line list could move
the total more than any of them and I cannot bound them from a desk: the sales tax rate where the owner
lives (8 % is the checkpoint's assumption; each point is about USD 30 to 50), a change of tariff treatment
between now and the order, and a design change forced by the first bench test of the wrist pitch axis or
the post stiffness.

One caution about my own numbers: 47 of my 58 expected prices on checkpoint lines are above the
checkpoint's. Each difference is small and argued in section 2.2, but they all point the same way. If the
checkpoint's allowances are right and mine are wrong, the answer is the low column, not the expected one.

## 7. Public price points used

Looked at on 13 December 2026 with generic component queries. "page fetched" means I read the page;
"search-result snippet" means the price was shown in a search result and the page itself was not read
(the stepper supplier's site refuses automated fetches); "by the checkpoint" means the checkpoint's ledger
of 12 December 2026 and I did not re-open the page.

<!-- cost:sources -->
| Source | Checked | What it gave | Used for |
|---|---|---|---|
| https://www.waveshare.com/st3215-servo.htm?sku=22414 | 2026-12-13 page fetched | ST3215 12 V: 21.99 single, 21.19, 20.79, 20.63 at higher quantities; 89 g; 30 kg cm stall, 2.7 A stall | c01, n22 |
| https://www.robotshop.com/products/waveshare-30kg-serial-bus-servo-high-precision-torque-w-360-deg-encoder | 2026-12-13 search-result snippet | same servo 28.24 with US tariffs included | c01 expected price |
| https://www.waveshare.com/st3235-servo.htm | 2026-12-13 page fetched | ST3235 aluminium-case servo, same 30 kg cm stall: 41.99 single, 40.29 at four | wrist alternatives, section 4.6 |
| https://openelab.com/products/feetech-sts3250-c001-ttl-servo | 2026-12-13 search-result snippet | STS3250 12 V 50 kg cm stall (16 kg cm rated): 99.00 with duties included; 97 and 125 elsewhere, both out of stock | wrist alternatives, section 4.6 |
| https://www.omc-stepperonline.com/ts-series-1-axis-2-0nm-283-28oz-in-nema-23-closed-loop-stepper-kit-w-2m-cable-1-clts20 | 2026-12-13 search-result snippet | closed-loop 2.0 N m NEMA 23 kit 88.46 single, 77.49 at 100; marketplace 81.00. Page refuses automated fetches | n01 |
| https://www.omc-stepperonline.com/nema-23-stepper-motor-2-0nm-283-22oz-in-with-24v-4-5w-electromagnetic-brake-23hs30-5004d-b280 | 2026-12-13 search-result snippet | braked NEMA 23: 40.90 single, 39.22 at five, 200 in stock | c05 |
| https://www.omc-stepperonline.com/3pcs-e-series-nema-23-bipolar-1-8deg-1-85nm-261-98oz-in-2-8a-57x57x76mm-4-wires-3-23he30-2804s | 2026-12-13 search-result snippet | three 23HE30-2804S for 42.27 | c09, c33 |
| https://www.seeedstudio.com/DM4340P-Actuator-p-6663.html | 2026-12-13 page fetched | DM4340P actuator 175.00, shipping and duties at checkout; 9 N m rated, 27 N m peak, about 375 g | n03 |
| https://www.roboticscenter.ai/ko/store/product/damiao-dm-j4340-2ec | 2026-12-13 search-result snippet | DM-J4340-2EC 24 V 215.00 in stock; DM-J4310-2EC 125 to 150 | n03 high, section 4.6 |
| https://www.newegg.com/p/34F-00KD-00014 | 2026-12-13 search-result snippet | 15 mm rail set, 2 x 1500 mm and 4 blocks: 83.22; a marketplace set 87.99 | c06 |
| https://www.rspsupply.com/p-696550-tslots-650046-aluminum-extrusion-per-inch-20mm-x-40mm-clear-must-order-cut-charge-per-piece.aspx | 2026-12-13 search-result snippet | 20 x 40 mm T-slot 0.35 per inch plus a cut charge per piece; a 24 inch retail pair 35.69 | c13 |
| https://homedepot.com/p/MIGHTY-MAX-BATTERY-ML12-12-12V-12AH-F2-SLA-AGM-DEEP-CYCLE-RECHARGEABLE-BATTERY-2-Pack-MAX3435087/323921405 | 2026-12-13 search-result snippet | two 12 V 12 Ah AGM batteries 54.99; 8.38 lb each | c16 |
| https://www.litime.com/collections/24v-batteries | 2026-12-13 search-result snippet | 24 V 25 Ah lithium iron phosphate pack 189.99 on promotion, 279.99 regular, 50 A continuous | n15 |
| https://www.bioennopower.com/products/24v-20ah-lfp-battery-black-pvc-pack-charger | 2026-12-13 search-result snippet | 24 V 20 Ah pack 369.99, 409.99 with charger | n15 high |
| https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_pushbuttons/gcx3136 | 2026-12-13 page fetched | GCX3136 emergency stop 15.50, 469 available | c21 |
| https://www.york-ind.com/buy-online/timing-belt-pulleys/3mm-htd-pitch-timing-belt-pulleys/timing-belt-pulley-3mm-htd-pitch-16-grooves-for-15mm-wide-belt-01875-bore-aluminum.html | 2026-12-13 search-result snippet | HTD 3M 16 tooth pulley for a 15 mm belt 15.65, seven week lead; a budget ten-pack 48.95 | c35 |
| https://zoro.com/service-caster-6-x-2-rubber-tread-on-cast-iron-keyed-drive-wheel-12-bore-scc-rss620-12-kw-2ss/i/G305442632 | 2026-12-13 search-result snippet | 6 x 2 inch keyed rubber drive wheel 178.99; plain-bore 6 inch rubber wheels 15.19 and 22.89 | c11 |
| https://www.seeedstudio.com/Orbbec-Gemini-2-3D-Camera-p-6464.html | 2026-12-13 search-result snippet | stereo depth camera 240.00 before duties; 269.00 with tariffs and 335.00 at other storefronts | n19 |
| https://zoro.com/intel-realsense-depth-camera-d435i-82635d435idk5p/i/G2235971 | 2026-12-13 search-result snippet | another depth camera class 389.99; 489.00 elsewhere | replacement value of the owner's camera |
| https://engadget.com/2332116/raspberry-pi-5-price-increase | 2026-12-13 search-result snippet | single-board computer prices in 2026: 8 GB board 175, 16 GB board 385, 2 GB board 77.50, 1 GB boards unchanged | n17 high case |
| https://www.cnx-software.com/2026/07/22/nvidia-increases-the-price-of-jetson-modules-and-devkits-by-up-to-101/ | 2026-12-13 search-result snippet | small GPU developer kit 399 after a July 2026 increase (249 at launch) | on-board computing, section 3 |
| https://computingforgeeks.com/mini-pc-prices/ | 2026-12-13 search-result snippet | 16 GB small x86 computers about 240 to 350 in 2026 | on-board computing, section 3 |
| https://vxb.com/products/10-pack-micro-limit-switch-kw12-3-with-roller-leve | 2026-12-13 search-result snippet | ten roller-lever microswitches 19.99; other listings 8.95 to 17.99 | n08 |
| https://www.walmart.com/ip/15822908143 | 2026-12-13 search-result snippet | 20 mm EVA foam sheet 13.9 x 39 inch 25.49 | n09 |
| https://www.thomsonreuters.com/en-us/help/onesource-global-trade/regulatory-insights/2025/april-7th---date-of-the-last-update-april-10th/us-bans-de-minimis-use-on-imports-from-china | 2026-12-13 search-result snippet | duty-free treatment of low-value parcels from China ended in May 2025; reported rates on such parcels 30 to 54 % | freight and duty lines, landed servo price |
<!-- /cost:sources -->

## 8. What would turn these estimates into prices

1. A layout drawing of the chassis and a wiring diagram, to replace four guessed lines with counts.
2. One delivered quotation each for the servos, the stepper parts and four CAN actuators.
3. A shop quotation for the hand parts at their drawn tolerances, or a decision to simplify the hand.
4. Bench tests the checkpoint already lists and has not been authorised to make: one wrist pitch pair
   against a load cell, one belt-reduced joint under load, post deflection with a weight at the hand.
5. A measured power draw over one simulated or real chore.

No purchase, quotation request or contact with any supplier was made for this review.
