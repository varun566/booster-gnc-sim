# Steps that need a human

Nothing in this file has been done. Run the steps in order from the repo folder.

1. Read the README, then practise the topics in Section 7 of the build plan. You need to be able to defend every line.
2. Create the public repo and push. This makes the code, your name and the commit email address public. Run `git log --format=%ae | sort -u` first to see which address that is.

   ```bash
   gh repo create varun566/booster-gnc-sim --public --source . --push
   ```

3. Open the Actions tab and confirm that all four CI jobs pass (Python 3.11 and 3.12, fast and slow), each in under 5 minutes. CI has never run. The tests have passed only on a Mac.
4. Only after step 3, use the resume bullet that says the tests run in continuous integration.
