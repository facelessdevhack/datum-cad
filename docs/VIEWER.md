# The viewer

`datum` contains a 3D viewer that runs in the browser, for working on a design together with an
AI agent. You click a part, a bore or a single face, write "make this 2 mm bigger", and the agent
gets your words together with the source line that made what you clicked. It edits the source,
builds again, and the page shows the result. You can also hide parts, cut the model open,
measure exactly, from any point to any other, pull an assembly apart and watch how it is put
together. The viewer never changes source itself.

**Parameters**, next to **Parts**, lists the numbers of the design: those of its contexts, and what
its parts are called with. Drag one or type another value, and the model follows: already while you
drag if the faster of the last two builds took no longer than 2 seconds, otherwise when you let go or
hold still. Below each number stands where the source sets it. The values are only on the screen, and
the bar says "values not in the source". **Send to agent** hands those you changed to the agent, which
writes them there.

| To | Mouse | Touchpad |
| --- | --- | --- |
| turn the model freely, as in Rhino: about the axes of the screen, around the middle of the picture. It can be tilted and turned upside down | drag with the right button | two fingers pressed and dragged |
| turn it as in Fusion: around the point under the pointer, and Z stays up. A tilted model stands up again | Shift and drag with the right button (not in Firefox, which opens its own menu then) | Shift and two fingers |
| move it | drag with the middle button, or Shift and drag | two fingers |
| move a part of a machine, see below | drag it with the left button, with no key | the same, pressed and dragged with one finger |
| zoom to the pointer | wheel | pinch |
| move the cut (S opens one) | drag its arrow, with Shift finely | the same |
| go one step back (deselect, stop measuring, put a dragged cut back) | Esc or Backspace | the same |
| fill the screen | the button with the two arrows, or Shift + F | the same |
| see the model only, without panels and bars | the button beside it, or O | the same |
| show or hide the parts, the details | P, D | the same |

Otherwise dragging with the left button alone does nothing.

**Moving parts.** A machine can be taken in the hand: over a part that moves, the pointer is an open
hand and the part lights up. Drag it, and it follows together with everything connected to it, as
far as its joints let it. Gears (`gear_drive`, `rack_drive`) are drawn turning the way they really turn, also
those that go round several times while you pull a slow shaft. The value stands at the pointer (`hub 4.64 mm`); at the end of a range it
stops and says so (`end of its range: 9.28 mm`). Esc puts it back where you took it. Let go, and
datum rounds the numbers (0.001 mm, 0.01 degrees), gives them to the parameters as if you had typed
them, and builds; the parts stay where they are until the build is there, and go back if it fails.
A gear train without a range that is driven through a linkage may come back with its gears turned by whole teeth: give
the driving pivot a range where that matters.
Only the values of what you moved are set. One that you bring back to where the model has it is
taken back again. If somebody else has set another one meanwhile, that stays, and a note says where.
Coil springs are squeezed or drawn out as you drag: their ends are exact, their wire looks squeezed
too. What has another shape in the new pose, such as a string over a pulley or a leaf spring, cannot
follow and turns pale until the build shows it. So does a part of another machine that the same
parameter moves. During the first seconds after the model this can also be a part that only stands
there. Details of a part say which values move it, or that it is fixed or only set down on another
part, or why nothing can be moved. The hand comes a few seconds after the model. There is none while
you measure or while Explode or Mounting is open; a cut is not shown while parts are away from their
places. A click still selects, and every other button, key and finger does what it did. On a phone
or tablet parts cannot be dragged; use the sliders. Nor can they under `datum configure`, which
shows one part alone.

A slider or number of **Parameters** that sets the position of a joint moves the parts at once, and
builds when you let go, or a moment after the last press of an arrow key. A joint that no parameter
sets has a row of its own under **Joints**, with its value and a slider over its range; of several
machines each has its own list. It is no parameter: the source does not know it by name, **Send to
agent** hands the value over, and **Save** leaves it out of the file.

After F, a standard view or a zoom to a part, the middle that the right button turns around is the
middle of what was framed. It stays the same point while you only turn. Once you have moved or
zoomed, it is what lies in the middle of the picture then.

**On a phone or a tablet** (open the same link; `--bind`, see [VIEWER_AGENT.md](VIEWER_AGENT.md))
everything one can touch is as large as a fingertip:

| To | Fingers |
| --- | --- |
| turn the model around the point under the finger | one finger |
| move it and zoom | two fingers |
| select | tap; hold for one more ("align this with that"); tap beside the model for nothing |
| zoom to a part | tap it twice |
| hide a part, show only it, select it as well | hold its name in the list |
| go one step back while measuring | the button beside the hint |

On a phone held upright the parts and the details lie under the model, one at a time; pull their
edge to make them larger, or down to close them. What does not fit into the bar is behind **⋮**.
Held sideways, or while the keyboard is out, the conversation is folded away behind the arrow before
the message box, which counts the answers you did not read.

Some finer points of measuring still need a keyboard: keeping a direction or an axis, going straight
up from the grid, and switching the snaps off for a moment.

**Measuring** (M) works as `Distance` does in Rhino: click a point, then another one. The line and
its length follow the pointer, and between the two clicks you can turn, move and zoom.

| While measuring | |
| --- | --- |
| the pointer near a corner, an edge, a circle | snaps to it: End, Mid, Center, Quad, Int, Perp, Tan, Edge, each with a switch. Center also from the rim and from the wall of a bore |
| on a face or a cut surface | the point right under the pointer |
| beside the model | the point on the grid. The grid takes the plane that faces you best (or Top, Front, Right, …), and can be put through a point or on a face |
| hold Alt (⌥) | no snapping |
| hold Shift | along X, Y or Z from the last point |
| Tab | keep the direction; a corner far away then gives only the length |
| Ctrl + click (⌘ + click) | start on the grid and go straight up from it; the next click is the height |
| C, A | go on from the last point and add up the lengths; an angle between three points |
| Esc | one step back, then out. The results stay until you remove them |

Every result says whether it is exact, can be copied, and can be added to your message ("make this
10 mm"). **Things** next to **Points** measures between whole faces, edges and parts instead: the
smallest distance, the distance of two axes, the angle of two faces.

**Explode** (E) pulls the parts of an assembly apart, with a slider from together to apart. It works
at once, along the connectors, with the note "Not checked yet"; when datum has found the mounting
order the parts glide to where the checked ways lead and the note goes. If there is no order, or a
part goes in another way than it leaves here, the card says "Not proven" and why. What is put
together before it goes in comes apart around its first part and stays beside it. **Groups** moves
the groups of the source apart first and then opens them. Hidden parts do not count: show only one
group, and only that opens.

**Mounting** (B) plays the mounting step by step, once the order is found: Space plays and pauses,
← and → go one step back and on, and the list jumps to any step. Parts that are not in yet are
hidden, those of the step are marked. What is not mounted (`reference(…)`: the field, a bought
servo) is there from the first step that fixes something to it, else after the last one. The card
says what datum has checked and what it has not. For a design without a proven order there are no
steps; the card names the parts that are stuck, and why.
While parts are away from their places, nothing can be measured or cut. On a phone both are behind
one button.

The page finds out by itself whether you scroll with a wheel or with two fingers. Where it is wrong
(a Magic Mouse is a touchpad to macOS), say so under **View → Scrolling**.

**Model only** gives the whole window to the model. The tools are small and faint until the pointer
comes near; the parts and the details slide in over the model when the pointer rests at the left or
right edge, and can be pinned; what you select is said on a small card; `/` opens a line to write to
the agent, and its answers come as cards. An answer you did not read stays marked at the message
button, and what else was said is behind the dot in the corner. It can be combined with full screen,
in any order.

**Full screen** takes away the bars of the browser and of the system, nothing else. Browsers end it
on Esc. Where they let the page have the key, a short Esc goes one step back and holding it leaves
full screen: Firefox from 151, Safari from 26.4, and Chrome or Edge for pages over https or from the
same computer. In Chrome over plain http, Esc only ends full screen, and the key for a step back is
Backspace. The list of keys in the viewer names the one that works.

Chrome and a page from another machine over plain http (`--bind 0.0.0.0:8123`, see VIEWER_AGENT.md):

| To | Do this once | Checked |
| --- | --- | --- |
| have Esc work in full screen | enter the page's address (`http://10.0.0.5:8123`) at `chrome://flags/#unsafely-treat-insecure-origin-as-secure` and enable it; Chrome then trusts this one address | Chrome 159 on Linux |
| have a window without any browser bars | start it with `--app=http://10.0.0.5:8123/`, on a Mac `open -na "Google Chrome" --args --app=http://10.0.0.5:8123/`. The system's own full screen (F11, Ctrl + Cmd + F) then shows the viewer alone, and Esc does not end it | Chrome 159 on Linux, not on a Mac |
| have it as an app | ⋮ → Cast, save and share → Install page as app. Over http the window keeps a bar that says "Not secure", unless the address is trusted as above | Chrome 159 on Linux |

In Safari from macOS 14, File → Add to Dock makes such an app (not checked).

The agent starts it. Register it once, then ask the agent to show you a design:

```sh
rustup target add wasm32-unknown-unknown
cargo build --release -p datum-cli
claude mcp add datum -- "$PWD/target/release/datum" mcp     # Claude Code, in this project
codex mcp add datum -- "$PWD/target/release/datum" mcp      # Codex
```

The tools, how your messages reach the agent and what to do when something is wrong:
[VIEWER_AGENT.md](VIEWER_AGENT.md). Without an agent, `datum configure` opens the same
viewer to try the arguments of one part, and Save writes them into a file.
