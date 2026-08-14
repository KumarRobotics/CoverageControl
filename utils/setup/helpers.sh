# --no-build-isolation means pip installs no build deps: they must be in the env.
# scikit-build-core normally injects setuptools_scm itself (metadata.version.provider),
# but only through the isolated-build hook, so install it here.
pip install "scikit-build-core>=0.10" setuptools_scm
pip install --no-build-isolation --config-settings=editable.rebuild=true -Cbuild-dir=build -ve.
pytest --ignore=python/tests/deprecated python/tests/ --ignore=python/tests/test_lpac_coverage.py -vv
