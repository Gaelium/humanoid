# cxfilm04 · Synchronized views of real recorded simulation states

Compare matched cxcloth15 placements across both motions.
Require the original two score files, audited prefixes, complete
block checks, matching machine and material hashes, and different
commands. Neither solver nor controller is run by the renderer.
Use only the archived 25 Hz geometry and sampled forces. Keep
every display sample at its original time. The Grip diagnostic
ends at 11.80 s before carry. The complete motion ends at
17.92 s. Contact bars are instantaneous sampled values. They
cannot resolve every 4 kHz contact or determine the final score.

Use the same OpenGL studio, three-dimensional mesh, rigid
transforms and optics in both columns. Require NVIDIA EGL on
the isolated GPU interpreter, cumulative guard readings and
the live native worker lease. Use one original 1:7 companion,
including encoding on the same CPU, with the extra thermal
and memory limits unchanged. Bound previews to 600 s and
complete renders to 2,400 s. Compare a pre-contact and a
closing view before a full export. Store every preview, frame
ledger, guard and continuous MP4 only in the local job folder.
Require a final decode of every frame at the original rate,
regular time axis and matching frame count and resolution.
No hardware or task credit from imagery.

Run `bash cx/fabric_film.sh preview grip short` after the
completion of both independent CPU audits. Then use
`bash cx/fabric_film.sh render grip short`. Substitute long
or full only after the corresponding pair is audited. Read
the result using `python -B -s -m cx.fabric_read ID`.
All attempts retain the same no-clobber and interruption rules
as the paired simulations.
