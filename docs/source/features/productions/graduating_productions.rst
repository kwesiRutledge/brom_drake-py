Graduating a Production
=======================

Every production in the catalog has a status:

- **Experimental**: it builds and runs, but its task is incomplete or its arguments may
  change.
- **Stable**: it does its whole task, it is tested, and its arguments will keep working.
- **Broken**: it is known not to work right now.

New productions start as experimental, which is the default in the catalog. A production
*graduates* when it becomes stable. Saphira only swaps stable productions for one another,
so graduating is also what lets a script of one production be tested in its relatives.

What it takes
-------------

1. **It does its whole task**, from start to finish, and tests run it on every arm it
   supports.
2. **Its arguments are settled.** Those that it shares with related productions are in
   their parent class, with the same names and meanings (see :doc:`scenarios`).
3. **People can use it without help.** Its catalog entry has a starter script that
   reports the production's metrics, a docs page, and an image.
4. **It runs in Saphira**: its starter does, and so do swaps to and from each related
   production. Saphira uses released versions, and swaps only stable productions, so check
   this with a local build of your branch.
5. **Its limits are written down** in the ``notes`` of its catalog entry.

How to do it
------------

Open a pull request that adds what the list above still lacks and changes the production's
``status`` in ``brom_drake/productions/catalog.py``. In its description, say how each point
is met, with a link to the tests and the results of the Saphira run.

``tests/productions/catalog_test.py`` checks points 3 and 5 for every stable production.
The productions that were stable before this process existed are listed there with what they
lack. Remove an entry when you fill it in; do not add new ones.

After it graduates
------------------

People's scripts, and test cases stored elsewhere, now depend on it. So:

- Renaming an argument keeps the old name working (see ``renamed_fields`` in
  :doc:`scenarios`).
- Removing an argument, or changing a default so that results change, is a breaking change.
  Say so in the release notes.
- Correcting the robot's model, such as replacing a placeholder value by a measured one, is
  not a breaking change. It does change results, so say so in the release notes too.
- If it stops working and cannot be fixed soon, mark it as broken and say why in its
  ``notes``.
