"""Experimental tier — research lane, TRL < 3, repo-only (DESIGN §2, "Two lanes").

The import path states the maturity: nothing in the library imports these
modules, they are excluded from the published wheel, and their APIs may change
without notice.

- ``c_export`` — JAX → C transpiler for controller leaves
"""
