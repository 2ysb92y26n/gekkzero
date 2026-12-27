# Releasing GekkZero

For maintainers. A version on crates.io can never be changed or deleted, only yanked, so every check comes before the
first upload.

Four version numbers are independent of each other. A release changes only the first one:

| Version | Where |
| --- | --- |
| Software | `workspace.package.version` in `Cargo.toml` |
| C ABI | `GEKKZERO_ABI_VERSION` in `gekkzero-ffi` and `gekkzero.h` |
| Road tiles | `GGTILE_VERSION` in `gekkzero-graph` |
| Traces | the topic `gekkzero.v1.raw` in `gekkzero-replay` |

## 1. Prepare

1. Set the version in `Cargo.toml`: once in `workspace.package`, and in every `gekkzero-*` line of
   `workspace.dependencies`. Run `cargo update --workspace` so that `Cargo.lock` follows. Before `1.0`, a breaking
   change needs a new minor version, and all crates share one version.
2. Update `version` in `CITATION.cff` and the section of the version in `CHANGELOG.md`.
3. Compare the public API with the last release: `cargo semver-checks --baseline-rev vLAST` for each library. It does not
   see changed return and parameter types, so also read the diff of the `pub fn` lines. Every break belongs in the
   changelog.
4. Run the [full checks](../CONTRIBUTING.md#full-checks), and look at the packages:

   ```bash
   cargo package --locked --workspace --exclude gekkzero-wasm
   python3 scripts/check_release.py --packages
   cargo publish --workspace --dry-run --locked
   tar tzf target/package/gekkzero-core-VERSION.crate
   ```

5. Go through the open pull requests and issues. A known regression is a reason to wait.
6. In the last pull request put the date into `CHANGELOG.md` and `date-released` into `CITATION.cff`. For the first
   release also remove "The crates are not on crates.io yet" from `README.md`.

After the merge, note the full commit ID of `main`. Everything below uses this commit. Wait until its CI and CodeQL runs
have succeeded.

## 2. Publish on crates.io

Work in a fresh clone:

```bash
git clone https://github.com/GekkGo/gekkzero release && cd release
git checkout --detach COMMIT && git status --short   # prints nothing
```

### The first time

crates.io accepts [Trusted Publishing](https://crates.io/docs/trusted-publishing) only for a crate that already exists,
so the first upload needs a token.

1. Sign in on crates.io with GitHub and confirm your email address.
2. Check that the names are free: `cargo info NAME --registry crates-io` finds nothing.
3. Create a token that expires after a day or two, with the scopes `publish-new` and `publish-update` and the crate
   pattern `gekkzero*`.
4. Run `cargo login` and paste the token at its prompt. Never put it into a command, a file of the repository or a CI
   secret.
5. Publish in this order. Each crate needs those before it:

   | | Crate | Needs |
   | --- | --- | --- |
   | 1 | `gekkzero-core` | |
   | 2 | `gekkzero-graph` | |
   | 3 | `gekkzero-anti-spoof` | core |
   | 4 | `gekkzero-fusion` | core, graph, anti-spoof |
   | 5 | `gekkzero-runtime` | core, fusion |
   | 6 | `gekkzero` | core, graph, anti-spoof, fusion, runtime |
   | 7 | `gekkzero-replay` | core, fusion |
   | 8 | `gekkzero-cli` | core, replay, fusion (tests) |
   | 9 | `gekkzero-graphc` | graph, core and fusion (tests) |

   ```bash
   cargo publish --locked -p gekkzero-core -p gekkzero-graph -p gekkzero-anti-spoof -p gekkzero-fusion -p gekkzero-runtime
   # then the others, one every ten minutes
   cargo publish --locked -p gekkzero
   ```

   crates.io lets an account create five new crates at once and then one every ten minutes. Check the present limits
   first, or ask help@crates.io for a higher one. New versions of existing crates have a far higher limit.
6. Run `cargo logout` and revoke the token on crates.io.
7. Add a second owner to every crate: `cargo owner --add github:GekkGo:TEAM NAME`.

### If it stops half way

Nothing is lost, and the crates that are up stay up. Do not change the commit.

- **429, too many new crates:** wait until the time in the message.
- **Timeout while waiting for the index:** the upload has usually worked. Look at `https://crates.io/crates/NAME`.
- **Go on:** `cargo publish` refuses to start if one of the given crates is already up, so name only the missing ones with
  `-p`. Its error message lists them.
- **A crate is broken:** yank it with `cargo yank NAME@VERSION`, fix it on `main`, and publish a new patch version of all
  crates. A version number cannot be used twice.
- **A token has leaked:** revoke it first, then check the versions and owners of every crate.

### Later versions

Set up Trusted Publishing for each crate under Settings on crates.io: owner `GekkGo`, repository `gekkzero`, workflow
`publish.yml`, environment `crates-io`. Then add that workflow. It should

- start only by `workflow_dispatch` on `main`, and only make a dry run unless told otherwise,
- take the commit ID as an input and stop if it is not the one it runs on,
- repeat the checks of step 1 in a job without `id-token: write`,
- publish in a second job with the environment `crates-io`, which needs the approval of a maintainer, and only there have
  `id-token: write`, for `rust-lang/crates-io-auth-action` pinned to a commit,
- skip crates whose version is already on crates.io, so that it can be run again.

Afterwards turn off token publishing for each crate on crates.io.

## 3. Check the upload

- Each crate's page shows the version, its README and `Apache-2.0 OR MIT`.
- `https://docs.rs/NAME/VERSION` has been built for every library. That can take a while.
- In an empty folder: `cargo init --name try && cargo add gekkzero && cargo build`, and
  `cargo install --locked gekkzero-cli --root ./try && ./try/bin/gekkzero bench --verify-determinism`. The digests must be
  those of the repository.
- `.cargo_vcs_info.json` in the downloaded packages names the commit.

## 4. Create the GitHub release

To get a DOI, switch the repository on in Zenodo's GitHub settings **before** this step: Zenodo only archives releases that
are created afterwards. It reads `CITATION.cff`. Do not add a `.zenodo.json`, because Zenodo would then ignore
`CITATION.cff`. Try it on [sandbox.zenodo.org](https://sandbox.zenodo.org) first if you have not used it before.

1. Run **Prepare release assets** on `main` and [verify the files](../SECURITY.md#verifying-release-assets). Its commit must
   be the published one, so do this before anything else is merged.
2. Create the tag `vVERSION` on that commit, signed if you have a key: `git tag -s vVERSION COMMIT`. Push it.
3. Create the release from the tag with those files. Name the commit, the platform of the library and the security
   advisories that apply, and link the changelog.

## 5. Cite it

Zenodo gives two DOIs. The **version DOI** always means this one version: use it in papers, together with the commit ID.
The **concept DOI** always leads to the newest version: use it in `README.md`.

1. Check the record on Zenodo: names, version and both licenses. Correct it there if needed.
2. Add the version DOI to `CITATION.cff` as `doi:` in a pull request. The archived copy cannot contain its own DOI. Remove
   it when you prepare the next version.
3. Add badges for crates.io, docs.rs and the DOI now that they lead somewhere, and update the website.
