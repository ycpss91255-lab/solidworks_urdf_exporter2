<!--
Keep this short. Reviewers read the diff, not a long description.
Large stacked PRs that don't reference an issue labelled `accepted` may be closed.
See CONTRIBUTING.md.
-->

## What & why (keep to a few lines)



## Linked issue
<!-- Implementation PRs must reference an issue labelled `accepted`. -->
Closes #

## How I verified this
<!-- What did you actually run? Which platforms? Not "should work" — what you observed. -->



## Failing case
<!-- Required for bug PRs. Use a public or synthetic fixture. -->
Base SHA:
Public fixture:
Command:
Expected:
Actual:

## Test record
<!-- Give observations and test names or parameter ids. Include red on base for bugs. -->
Positive:
Negative:
Abnormal:

## Review
<!-- Fill each line. Explain why any inapplicable item does not apply. -->
1. Scope: <!-- consumer and broken contract, or feature rationale -->
2. Defaults: <!-- promises, existing data, same-fixture output comparison and opt-ins -->
3. Tests: <!-- three case kinds and an additional edge case -->
4. Reuse: <!-- existing decision helper and callers -->
5. Float: <!-- frames, units, limits, ordering and ties -->
6. Platform: <!-- Windows/Linux, explicit text encoding, newlines and case -->
7. Exceptions: <!-- narrow handlers, reason for empty JS catch, accurate diagnostics -->
8. Entry points: <!-- CLI/API/UI/docs, dependencies and artifact read-back -->

## Demo (required for UI / user-visible changes)
<!--
Drag a short screen recording of the new behavior into this box.
A before/after screenshot is fine for a purely static visual change.
Leave blank only if this PR changes no user-visible behavior.
-->



## AI usage disclosure (required)
<!-- Pick one and fill in. See the AI usage policy in CONTRIBUTING.md. -->
- [ ] No AI was used.
- [ ] AI was used. Tool(s): `____`. Extent: `____` (e.g. drafted code, reviewed & edited by hand).

## Checklist
- [ ] This PR is one focused change (not a large stack of dependent branches).
- [ ] If this changes the UI / user-visible behavior, I attached a demo video or before/after screenshot above.
- [ ] Tests and build pass locally.
- [ ] I ran the change and confirmed it does what this PR claims.
- [ ] I understand every line I'm submitting.
