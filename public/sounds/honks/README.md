# Honk sounds

Put honk sound files here (`.wav`, `.mp3`, `.ogg`, `.m4a`, `.webm`). Each press of **Honk** in the
cockpit plays a random one on the truck's speaker; with none here it plays the synthesised honk
(`js/honk.js`).

- Only use sounds you have the right to use: ones you made, AI-generated ones under the generator's
  terms, or free-licensed recordings (note credits below).
- Keep them short (under ~1 s) and trimmed of silence; they play at a fixed level, so normalise them.
- The files are not committed (see `.gitignore`). They reach the truck when the phone app is rebuilt
  (`android/build.sh --install`) and the cockpit/relay when `public/` is deployed.

## Credits

<!-- file — source / author — licence -->
