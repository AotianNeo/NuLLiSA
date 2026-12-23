#!/bin/bash
set -eo pipefail
sed s/wave3_eviction.c/wave4a.c/ tests/wave3_eviction.sh | bash
LC_HVDBT_AOT_CACHE=/tmp/storm.aot bash tests/wave3_eviction.sh
LC_HVDBT_AOT_CACHE=/tmp/storm.aot bash tests/wave3_eviction.sh
