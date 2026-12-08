#!/usr/bin/env bash
# bash .github/report.sh <title> <log>: the end of a log as one GitHub Actions error annotation
# (the workflow commands need %, CR and LF escaped to keep the log in one annotation).
msg=$(tail -c 20000 "$2" | sed -e ':a' -e 'N' -e '$!ba' -e 's/%/%25/g' -e 's/\r/%0D/g' -e 's/\n/%0A/g')
echo "::error title=$1::$msg"
