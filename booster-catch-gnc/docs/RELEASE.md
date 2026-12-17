# How to publish the thesis

Nothing has been published yet. These are the steps for the authors.

## 1. Before publishing (one-time checks)

1. Optional: to add acknowledgements, write them in `thesis/frontmatter/acknowledgements.tex` and add `\input{frontmatter/acknowledgements}` after the summary in `thesis/main.tex`. Check the AI-assistance statement in `thesis/frontmatter/statements.tex`.
2. Optionally paste the full CC BY 4.0 legal code into `LICENSE-text` (from https://creativecommons.org/licenses/by/4.0/legalcode.txt).
3. Decide whether to keep `docs/gate1_author_email_draft.md` (an unsent draft email to other researchers) in the public repository; delete it if not.
4. Rebuild: `make test` and `make thesis`. Check that `thesis/main.pdf` has no "??".

## 2. GitHub repository

1. Create an empty public repository on GitHub, here `codebyankita/Rocket-Thesis` (no README, licence or .gitignore; they are already here).
2. In this folder:
   ```bash
   git init
   git add .
   git commit -m "Catching a Falling Rocket"
   git branch -M main
   git remote add origin https://github.com/codebyankita/Rocket-Thesis.git
   git push -u origin main
   ```
   The repository is about 25 MB, mostly simulation logs and figure PDFs. No file is above GitHub's 100 MB limit.
3. `CITATION.cff` already points to https://github.com/codebyankita/Rocket-Thesis.

## 3. Zenodo DOI (permanent, citable copy)

1. Sign in at https://zenodo.org with your GitHub account.
2. In Zenodo: account menu, "GitHub", find `Rocket-Thesis` and switch it **on**. Zenodo will archive every GitHub release from now on.
3. On GitHub: "Releases", "Draft a new release", tag `thesis` (GitHub needs a tag name; it is not shown in the thesis), title "Catching a Falling Rocket", and attach `thesis/main.pdf` (renamed `Catching_a_Falling_Rocket.pdf`) as a release asset. Publish.
4. Within a few minutes Zenodo creates a record with a DOI. Open it, check the authors, title, licence (choose CC BY 4.0 for the record, since it contains the thesis), keywords and description (copy the abstract), and save.
5. Add the DOI badge Zenodo gives you to the top of `README.md`, add `doi: 10.5281/zenodo.<number>` to `CITATION.cff`, and push. If you ever correct the thesis, a new GitHub release gets its own DOI under the same concept DOI.

## 4. Optional

- Upload the PDF to a preprint server (for example arXiv, category eess.SY or physics.space-ph, which needs an endorser) or to ResearchGate, citing the Zenodo DOI.
- Publish `web/catch_demo.html` with GitHub Pages (Settings, Pages, deploy from branch `main`, folder `/web` via a small `index.html` that links to it).
