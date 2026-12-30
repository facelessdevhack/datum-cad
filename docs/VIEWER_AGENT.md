# The viewer, for agents

`datum mcp` shows a design to the user in the browser and brings you what they say about it.
The user clicks a bore and writes "2 mm bigger"; you get the text together with the source line
that made the bore. You change the source, the viewer never does.

## Set it up (once)

```sh
rustup target add wasm32-unknown-unknown
cargo build --release -p datum-cli                             # → target/release/datum
claude mcp add datum -- /abs/path/target/release/datum mcp     # Claude Code, in this project (-s user: in all)
codex mcp add datum -- /abs/path/target/release/datum mcp      # Codex
```

Any other client: a stdio MCP server, command `/abs/path/target/release/datum`, argument `mcp`.
The client starts it and ends it with the session. One server shows one design at a time.

## The loop

1. `open(design)` builds the design and returns a link. Give the link to the user.
2. Get their message: from `inbox`, or it arrives by itself ([below](#how-messages-reach-you)).
3. Edit the `.datum` source at the line the message names.
4. `show()` builds what you edited. On `REJECTED`, fix the errors it prints and call it again.
   The viewer does not notice edits by itself.
5. `reply(message_id, text)`: what you changed, in a sentence or two. Answer every message.

`show` only builds. It proves no clearance, joint or strength: run `datum verify` /
`datum assembly` before you call a design right.

## Which tool for what

| You want | Tool | Without the server |
| --- | --- | --- |
| the source line and the face at a coordinate | `lookup` | `datum lookup <PATH> --at x,y,z` |
| a gap, diameter, angle, length | `measure` | `datum inspect <PATH> --ray …` |
| wall thickness, depth, what is inside | `section` | `datum inspect <PATH> --section x=0` |
| an overview of a design you do not know | `render` | `datum draw <PATH> -o x.png --color-by part` |
| a slanted view, a view from below, a close-up | `render` (`camera_from`, `frame`, or `camera`); the user's camera stays | `datum draw <PATH> -o x.png --color-by part --from 1,1,-1 --frame <name>` |
| the design as the user sees it at the viewer | `render` with `color_by: viewer` (any camera, `frame`, `parts`, `section`); no browser, the user's page stays | `datum draw <PATH> -o x.png --color-by viewer [--from 1,1,-1]` |
| what the user saw when they clicked (in colours that tell the parts apart) | `user_view` | |
| the user to look at something | `layout` (hide, highlight, camera, cut) | |
| to show how it goes together | `layout` (`explode`, `step`) | `datum assembly <PATH>` prints the verified order, with the steps of a mechanism, bolts or springs; `datum draw <PATH> -o x.pdf --exploded` is a sheet of it |

`viewer` draws the viewer's light theme, shading, edges and colour per part. It does not follow
what the user chose at their page (dark theme, colours per step, grid, hidden parts, an exploded
view).

Measure instead of judging a picture. `render` gives every part one flat colour and a legend with
names and source lines; sizes and gaps are not to be read off it.

The volume `measure` gives for a part counts what its solids share once. Where they overlap, that can take
minutes (printed threads), at most the `--build-timeout`. A client that gives up waiting does not stop it:
call `measure` again later. Where the volume is known only between two bounds, or could not be measured in
time, the answer says so; the box is there all the same. An answer without a word about the
volume is about something that has none to tell: an open surface, or a mesh that does not say what is inside.

The area of a part is that of its outside: where solids of it overlap or touch, the faces inside are not
counted, and it is measured with the volume. Where that cannot be told, the answer says why.

A build can warn that a part cannot be shown (`E0471`), or that an assembly is shown without its
bolts, nuts and springs. `measure` then refuses that part and every group it belongs to and names
what is missing, because the numbers would be those of the rest. Measure the other parts one by one.
`lookup` and `section` answer about the rest and start with `Without …`, which names what is missing: it
may lie right there.

`user_view(message_id)` gives one picture per thing the user selected, in the order of the clicks,
each from their camera at that click and with their cut; for a message without a selection one
picture of their view. What they measured on a build that none of these shows has a picture of its
own. Use it when the words and the facts in the message do not settle what they
mean. The first pick is red, the second blue, in every picture; the other steps of their parts are
light, cut material is dark gray, a ring with a cross marks the click, and the text before each
picture says what every colour is. Only the parts something was selected in are drawn;
`others = true` draws everything the user saw. The pictures are of the build the user clicked on,
also after `show`, and can be had until you `reply`. One answer has at most 8 of them; it says
what is left out, and `first = 9` gets the next.

`layout(explode = 0.6)` pulls the parts of an assembly apart, each along the way it goes in; with
`explode_by = "groups"` the groups the source makes come apart first and then open.
`layout(step = 3)` shows step 3 of the mounting and tells you its text and how many there are; when
the design emits several assemblies, `step_of` names the one you mean. Give `explode` or `step`, not
both, and no `section` with either. A step is shown until the next build, which begins with all parts
in place. The first `step` after a build waits for the search for the mounting order, which takes
minutes for a big assembly and is stopped after six times the `--build-timeout` (30 minutes without
the option). A client that gives up waiting does not stop it: call `layout` again later. `show` never
searches, and `explode` does not wait: it starts along the connectors and takes over the proven ways
when they are known. When there is no order the answer names the stuck parts, and only `explode`
works; with values the user tries that is said of the model with those, and the source was not
judged. A message from such a view says so: which step and its text, or how far exploded and whether
the ways are proven, or still those of an earlier build. Its positions are those of the assembled
design, not where the user saw them, while `user_view` draws the parts where the user saw them.

Name things by part (`cover`), construction step (`blank`), source line (`plates.datum:16`) or id.
An id carries its build: `face:7@1` is face 7 of build 1. Ids change with every build and an old
one is refused, so get a new one with `lookup`. In a `layout` a face stands for the whole step that
made it, and what an id named stays hidden or marked over rebuilds.

A message can carry measurements the user attached ("make this 10 mm"): `Measured:` with the
number, dx dy dz, whether it is exact, and for both ends the coordinates and what they lie on (part,
step, source line) like a pick. It is called exact only when the geometry gave both places. When the
user chose one by eye, also on a face or an edge, or on a cut they moved with the mouse, it says
"not exact": the number is right for the two places, but nobody meant them to 0.01 mm. A point "in
free space" lies on nothing: its plane and its height above that are said instead, or what it is
level with. `user_view` draws the line black with a white rim.

An answer that starts with `STALE` is about older source: a file of the design (an import, a STEP
file and `datum.toml` count too) is not the one the last build read, also when an older version was
put back, a `.datum` file was added to a module folder, or the last build failed and it is not
certain that only [values the user tries](#values-the-user-tries) are why. A file that was only
touched or saved again as it was is no change, nor is a new design with a `fn main` of its own beside a
design that is one file. Call `show` first if that matters.

## Values the user tries

The user has a panel with the parameters of the design: those of its contexts (`c.tb`), the
defaulted parameters of the functions `fn main` emits, and the numbers in those calls. They drag a
slider or type a number and see the model with it, while they drag if builds are quick. No source
changes by that, and there is no button for it: you write the values they want to keep. You see:

- **A message with values**, when the user presses "Send to agent". It names for each value the
  place (`plate.datum:3:21`), the expression there, the old and the new value, and says when a
  formula stands there: a number in its place follows the other values no more. In the data they
  are `parameters`. Write them into the source, call `show`, then `reply`.
  The position of a joint that no parameter sets is in `joints`: write it as the `at` of that
  joint, or take the `at` away where it says `released`. `NOT IN THE SOURCE` names it too if the
  source puts the joint elsewhere after your next `show`.
- **`TRIED VALUES: build 7 was made with …`** at the start of an answer (`tried` in the data): the
  build has values the source does not have. The numbers are right for what the user sees, and not
  for the source. `show`, `lookup`, `measure`, `section`, `render`, `user_view`, and `layout` with
  `explode` or `step` say it, and a message says it of the builds it is about: what the user
  selected, and what they looked at when they sent it. "This plate is too thick" may be about a
  thickness the source does not have. Do not write such values into the source unasked. To see the
  source alone, ask the user to press "Reset all".
- **`TRIED VALUES FAIL: build 8 failed with …`** at the start of an answer
  (`tried_and_failed` in the data): the last good build was made from the source as it is now, and
  only the values the user tries break it. There is nothing for you to fix. The answer names them,
  and the build it is about.
- **`NOT IN THE SOURCE: the user sent you …`** at the start of an answer to `show`
  (`not_in_the_source` in the data). Values you have got are over with your next `show`: from then
  on the viewer has the source's. This names those the source does not have. Put them in, or tell
  the user why not. Values the user has not sent you stay on their screen.
- **`REJECTED` with `TRIED VALUES` before it**, or `STALE` with them: the source is another one too
  since the last good build, so it may be that or these values. `datum check` looks at the source
  alone.

With several calls of a function in `fn main`, a parameter has the number of its call in its name
(`plate@2.w`), or the name of the `let` it is bound to (`plate@left.w`). A number means another call
as soon as one is added before it. So when you change those calls and it is not certain that the name
still means the same one, a value the user holds there is dropped, their page tells them, and
`NOT IN THE SOURCE` does not mention it. With a `let` for each call that does not happen.

`open(design, function)` shows one part function alone, with a panel for its parameters. The user
can send you the values there too, or save them. Save writes `<function>.gen.datum` next to the
design (`alias-part.gen.datum` for `alias::part`, and `<file>.<function>.gen.datum` in a folder of
designs with a `fn main` each, where another one can have a part of that name); the answer says
which file. Take the values over into the source. If a second design with such a part came later,
the values in `<function>.gen.datum` are not taken over, since they may be of either, and the answer
says so. An earlier file of that kind gives the panel its values back; those the part has no
parameter for any more are dropped, and the answer says which. Save never replaces a file that
somebody has changed by hand, nor the values of another part that is still there, or may be: a
design beside the file has errors, for example. Other numbers in the file are no such change: the
panel takes them over. A text written into it is one: write it in the source instead.

## How messages reach you

**`inbox`** works in every client. Call it when you would otherwise end your turn. It waits 50 s
(`wait_seconds`, at most 1500); empty is normal, call again. Nothing is lost between two calls.
Claude Code moves a long call to the background and wakes you with its result, so there one
`inbox(wait_seconds = 1500)` is enough.

**Push** works only in Claude Code and only in a session started like this (a research preview;
`datum` is the name given to `claude mcp add`):

```sh
claude --dangerously-load-development-channels server:datum
```

It asks for a confirmation at every start, and `claude -p` ignores it. The first message comes as a
notice that asks you to call `inbox` with a `push_code`. Do that once: it proves that pushes
arrive, and from then on every message comes in full by itself.

## When something is wrong

| What you see | What to do |
| --- | --- |
| "message 3 has not been read yet" | `reply` before `inbox`. Read it first; it is still in the queue. |
| `CRASHED` | A bug in datum or the kernel, not in your source. The answer and the log have the last lines it wrote. Run `datum build <PATH>`: if that fails too, undo or simplify the last change. |
| `TIMED OUT` | The build took longer than 300 s. Show one part with `open(design, function)`, or register the server with `--build-timeout 900`. |
| "the search for the mounting order was stopped" | It may take six times as long as a build, 1800 s without the option: a larger `--build-timeout`. `layout(explode = …)` works without it. |
| The user wrote, the agent got nothing | The page says "Agent is not listening": the message waits, tell the agent to call `inbox`. `claude mcp list` must say `Connected`. For push, the session must have been started with the flag above. |
| "The server sent something this page could not read" | The page has asked for it once more already, in vain. The next build brings what is missing. If the note comes again, the log says what was wrong. |
| "This page is out of date" | The page is from another version of datum than the server. Reload it. |
| "Connection lost", "datum does not answer" | The agent's session has ended and the server with it. `open` in a new session gives a new link. |
| "The datum viewer refused this" | The page was opened under a full domain name. Open it by IP address or by the computer's short name, or see `--any-origin` [below](#from-another-machine). |
| The page opens, but says "datum does not answer" while the server runs | Look for `connection refused` in the log: it names the `Host` and the `Origin` that the browser sent. A proxy in between must pass on `Host` as it is. |
| "cannot listen on …" | Another viewer has that `--bind` port. Take another one, or leave `--bind` out: it then takes a free port. |
| "cannot make a folder for the builds' files" | `$TMPDIR` (or `/tmp`) is missing, full or not writable. |
| You built datum again | A running server stays the old version. Start a new session. |

The log is `~/.local/state/datum/mcp-<pid>.log` (`$XDG_STATE_HOME/datum/` when that is set);
`datum configure` writes `configure-<pid>.log` there. It holds the conversation, so only you can read
it. Every start deletes the logs there that nobody has written to for 7 days and whose server has
ended.

## From another machine

Register the server with an address others can reach, and open `http://<this machine>:8123/` there.
There is no password, whoever reaches the port can use it.

```sh
claude mcp add datum -- /abs/path/target/release/datum mcp --bind 0.0.0.0:8123
```

`<this machine>` is its IP address, or its name if that has no dot (`mypc`) or ends in `.local`. Under
a full domain name (`mypc.example.org`) the page only says why it is refused.

A browser lets every website the user visits connect to the viewer, wherever it is served. So the
viewer accepts a page only if it came from the very address and port that it connects to (`Origin` and
`Host`), and none under a full domain name, which a website can point at this machine. A connection to
`/ws` without an `Origin`, as programs that are no browser make it, is accepted under any name.

`--any-origin` for `datum mcp` and `datum configure`, or `DATUM_VIEWER_ANY_ORIGIN=1` in the environment
of either, lets in every website and every host name: any website the user visits can then see the
design and write to you in their name.
