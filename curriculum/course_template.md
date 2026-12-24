# Course Authoring Standard

Use this template when adding a new lecture or substantially extending an existing one. The objective is consistent academic depth without forcing every subject into identical length or pretending that every topic has the same mathematical prerequisites.

## Required course header

- **Course title**
- **Level:** introductory / intermediate / advanced undergraduate / graduate
- **Prerequisites:** specific concepts, not vague labels
- **Estimated workload:** separate lecture, reading, coding, and project hours when known; do not invent precise hours
- **Software and versions:** required versus optional dependencies
- **Related courses:** links to prerequisites and follow-on material
- **Scope and exclusions:** what the course does and does not establish

## 1. Motivation and engineering context

Explain the problem being solved, where it appears in robotics, and why the topic matters. Define the system boundary and distinguish the idealized mathematical problem from the physical implementation.

## 2. Learning outcomes

Use observable verbs: derive, calculate, implement, compare, diagnose, validate, justify, or design. Avoid vague outcomes such as "understand everything."

## 3. Notation, units, and conventions

Define symbols before use. State SI units, angle units, coordinate-frame notation, axis conventions, quaternion ordering, Euler convention, matrix multiplication convention, and time/reference conventions where applicable.

For transforms, explicitly state what the notation means. For example, if ( {}^A T_B ) maps coordinates expressed in frame B into frame A, write the mapping ( {}^A p = {}^A T_B {}^B p ). Do not assume every library uses the same convention.

## 4. Theory and derivation

- State assumptions and model boundaries.
- Derive central equations step by step.
- Explain physical or geometric meaning of each term.
- Identify conditions for existence, uniqueness, stability, and numerical conditioning where relevant.
- Include at least one worked numerical example with units.
- Cite authoritative references for nontrivial claims and standards.

## 5. Algorithm and implementation

Provide readable pseudocode before complex code. Identify inputs, outputs, invariants, preconditions, failure modes, and computational complexity when meaningful. Separate pedagogical examples from production implementations.

## 6. Worked examples

Include normal cases and at least one boundary or failure case. Show intermediate calculations sufficiently for a learner to reproduce the result.

## 7. Practical laboratory

State:
- learning objective and expected deliverable;
- environment setup and exact dependencies;
- dataset or synthetic-data generation method;
- commands to run;
- expected output or invariant;
- test command;
- cleanup and reproducibility notes.

Prefer deterministic seeds for stochastic demonstrations. If outputs depend on hardware, drivers, solvers, or random sampling, state the relevant conditions rather than promising identical output.

## 8. Exercises and solutions

Include a progression:
1. Conceptual questions.
2. Short derivations.
3. Numerical calculations.
4. Code implementation.
5. Debugging and failure analysis.
6. Open-ended design or research question.

Keep student prompts separate from reference solutions. A test is evidence for the behavior it checks, not a substitute for explanation or proof.

## 9. Assessment and engineering judgment

Specify what a correct answer must demonstrate: assumptions, units, reasoning, residuals, constraints, test evidence, and limitations. Include partial-credit criteria for sound methods with arithmetic or implementation mistakes.

## 10. Limitations, safety, and further study

Explain simplifications and unmodeled effects. State whether an example is offline, simulation-only, or suitable for a controlled hardware experiment subject to external approvals. List useful primary references and next courses.

## Quality checklist

- [ ] Learning outcomes are measurable.
- [ ] Prerequisites are explicit and sufficient.
- [ ] Notation, frames, units, and conventions are defined.
- [ ] Equations are dimensionally and mathematically consistent.
- [ ] Worked examples can be independently reproduced.
- [ ] Code is runnable in the stated environment.
- [ ] Tests cover normal, boundary, and invalid inputs.
- [ ] Expected outputs are grounded in execution or analytic derivation.
- [ ] Limitations and failure modes are explicit.
- [ ] Links resolve to existing repository paths.
- [ ] No unsupported benchmark, certification, or safety claim is presented.
