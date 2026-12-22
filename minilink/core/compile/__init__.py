"""
Compilation framework: a system compiled into an evaluator, one per time model.

Import from defining modules, for example::

    from minilink.core.compile.compiler import compile
    from minilink.core.compile.plan import ExecutionPlan, StepExecutionPlan, build_execution_plan
    from minilink.core.compile.evaluators.flow import FlowEvaluator
    from minilink.core.compile.evaluators.discrete import StepEvaluator

Every evaluator runs on NumPy or JAX (``compile(system, backend=...)``); JAX is
imported only by a JAX evaluator.
"""
