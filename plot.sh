#!/usr/bin/env bash

mkdir -p ./figures/
matlab -batch 'plot_states'

mv ./*_attitude.png figures/
mv ./*_tracking_error.png figures/
mv ./pointing_validation.png figures/

echo "Figures moved to $(pwd)/figures/"
