# Security

**Please do not report a security hole in a public issue.** Use
[Report a vulnerability](https://github.com/hlvs-apps/datum-cad/security/advisories/new): only the maintainers see it.
Say what an attacker can do, and add the smallest source, file or command that shows it.

Repairs go into `main`. There are no older versions that get them too, so check that the newest `main` still has the hole.

## What counts

datum is made to compile sources that nobody has read, for example those of an AI. So these are security holes:

- a `.datum` source that runs a program, or reads or writes a file it should not reach
  (an `import` outside the project is the error `E0389`);
- a source or an imported STEP, STL or font file that corrupts memory;
- a pull request that gets at a secret of this repository, or changes how it is tested without being stopped.

Not a security hole, but a bug for an [issue](https://github.com/hlvs-apps/datum-cad/issues/new/choose): a wrong
design that passes, a source that never ends, or a crash with an error message.

## The viewer is for private use only

Nothing about the viewer counts as a security hole. It has no password and no other protection: whoever or whatever
reaches it can see the design and write to your agent. Use it on your own computer or in a network you trust, and
never put it on the internet.
