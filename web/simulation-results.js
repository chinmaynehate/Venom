// simulation-results.js -- the Simulation Results tab: static evidence, only the shared page chrome.
import { initChrome } from "./ui.js";

initChrome("header.tab-head > *, main section > *");

import("./reality.js?v=141").then((m) => { m.mountWall(document.querySelector("[data-wall]")); m.playInView([...document.querySelectorAll(".so-card video")]); m.mountReality(document.querySelector("[data-gaits]"), m.ALL()); });
