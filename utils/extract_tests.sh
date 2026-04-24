#!/usr/bin/env bash

# Task 8
grep '^15,'  integration__500s__point_sun.csv | awk -F', ' '{print $3, $4, $5}' > task08_mrp_bn_point_sun_15s.txt
grep '^100,' integration__500s__point_sun.csv | awk -F', ' '{print $3, $4, $5}' > task08_mrp_bn_point_sun_100s.txt
grep '^200,' integration__500s__point_sun.csv | awk -F', ' '{print $3, $4, $5}' > task08_mrp_bn_point_sun_200s.txt
grep '^400,' integration__500s__point_sun.csv | awk -F', ' '{print $3, $4, $5}' > task08_mrp_bn_point_sun_400s.txt

# Task 9
grep '^15,'  integration__500s__point_nadir.csv | awk -F', ' '{print $3, $4, $5}' > task09_mrp_bn_point_nadir_15s.txt
grep '^100,' integration__500s__point_nadir.csv | awk -F', ' '{print $3, $4, $5}' > task09_mrp_bn_point_nadir_100s.txt
grep '^200,' integration__500s__point_nadir.csv | awk -F', ' '{print $3, $4, $5}' > task09_mrp_bn_point_nadir_200s.txt
grep '^400,' integration__500s__point_nadir.csv | awk -F', ' '{print $3, $4, $5}' > task09_mrp_bn_point_nadir_400s.txt

# Task 10
grep '^15,'  integration__500s__point_gmo.csv | awk -F', ' '{print $3, $4, $5}' > task10_mrp_bn_point_gmo_15s.txt
grep '^100,' integration__500s__point_gmo.csv | awk -F', ' '{print $3, $4, $5}' > task10_mrp_bn_point_gmo_100s.txt
grep '^200,' integration__500s__point_gmo.csv | awk -F', ' '{print $3, $4, $5}' > task10_mrp_bn_point_gmo_200s.txt
grep '^400,' integration__500s__point_gmo.csv | awk -F', ' '{print $3, $4, $5}' > task10_mrp_bn_point_gmo_400s.txt

# Task 11
grep -E  '\d*, 300.0' integration__6500s__final.csv | head -n1 | awk -F', ' '{print $3, $4, $5}' > task11_mrp_bn_final_300s.txt
grep -E '\d*, 2100.0' integration__6500s__final.csv | head -n1 | awk -F', ' '{print $3, $4, $5}' > task11_mrp_bn_final_2100s.txt
grep -E '\d*, 3400.0' integration__6500s__final.csv | head -n1 | awk -F', ' '{print $3, $4, $5}' > task11_mrp_bn_final_3400s.txt
grep -E '\d*, 4400.0' integration__6500s__final.csv | head -n1 | awk -F', ' '{print $3, $4, $5}' > task11_mrp_bn_final_4400s.txt
grep -E '\d*, 5600.0' integration__6500s__final.csv | head -n1 | awk -F', ' '{print $3, $4, $5}' > task11_mrp_bn_final_5600s.txt
