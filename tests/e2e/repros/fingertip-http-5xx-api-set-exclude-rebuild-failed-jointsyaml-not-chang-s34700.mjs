// Replays a sequence the UI fuzzer shrank (oracle: http).
// Exits 1 while the bug is there, 0 once it is fixed.
//   node tests/e2e/repros/fingertip-http-5xx-api-set-exclude-rebuild-failed-jointsyaml-not-chang-s34700.mjs
import { replayFile } from '../fuzz.mjs';
process.exit(await replayFile(new URL('./fingertip-http-5xx-api-set-exclude-rebuild-failed-jointsyaml-not-chang-s34700.json', import.meta.url)));
