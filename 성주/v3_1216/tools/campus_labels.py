#!/usr/bin/env python3
# 12/16 sungju: CBNU building number + name labels above the real-footprint buildings (ASCII only)
# Data (c) OpenStreetMap contributors, ODbL 1.0
# usage: ~/campus_mobility_sim/.venv-carla/bin/python ~/sj/campus_labels.py [--codes-only]
import sys, time
import carla
LABELS = [
    [480.2, 248.5, 24.0, "S1-6 Natural Science 6"],
    [474.6, 305.5, 16.0, "S1-5 Natural Science 5"],
    [380.9, 267.7, 16.0, "S4-2 Nightingale Hall (Nursing)"],
    [347.1, 309.0, 16.0, "S4-1 Electronics & IT 3"],
    [367.0, 385.8, 4.0, "S3 Admin Annex"],
    [438.0, 401.6, 12.0, "S2 IT Center"],
    [550.6, 385.0, 16.0, "S1-4 Natural Science 4"],
    [496.7, 47.2, 16.0, "E12-1 Vet Medicine & Animal Hospital"],
    [498.4, 108.1, 24.0, "E12-3 Lab Animal Center"],
    [569.2, 71.4, 12.0, "E12-2 Vet Medicine 2"],
    [592.9, 256.7, 36.0, "E9 Joint Research Institute"],
    [649.7, 225.2, 24.0, "E10 Joint Education Hall"],
    [617.1, 627.7, 12.0, "N12 Central Library (Old)"],
    [360.8, 791.6, 36.0, "N10 University HQ"],
    [393.8, 810.7, 12.0, "N10 International Affairs"],
    [204.5, 732.6, 12.0, "S21-4 Agriculture Lecture Hall"],
    [200.2, 803.3, 16.0, "S21-5 Agriculture Lab"],
    [87.2, 743.6, 12.0, "S21-3 Agri-Tech Center"],
    [85.0, 710.7, 4.0, "S21-2 Forest Products Plant"],
    [171.5, 667.5, 24.0, "S20 Bio Research Center"],
    [114.4, 662.9, 8.0, "S19 Central Research Lab"],
    [77.2, 630.8, 12.0, "Seungni Hall"],
    [165.0, 531.1, 12.0, "Yangseongjae Dorm"],
    [146.0, 492.6, 28.0, "S17-3 Sinmin Hall"],
    [198.0, 493.4, 40.0, "S17-2 Myeongdeok Hall"],
    [173.1, 575.2, 52.0, "S17-1 Jiseon Hall"],
    [566.4, 805.6, 20.0, "N13 Business School"],
    [603.8, 881.8, 20.0, "N16-2 Art Hall"],
    [544.5, 907.8, 28.0, "N14 Humanities & Social Sci"],
    [645.8, 762.6, 16.0, "N15 Social Science"],
    [684.4, 707.3, 16.0, "Sejong Policy School"],
    [730.6, 796.2, 16.0, "N16-1 Humanities"],
    [704.4, 888.5, 12.0, "N16-3 Fine Arts"],
    [678.6, 930.8, 20.0, "Jeongui Hall"],
    [648.6, 918.1, 20.0, "Jilli Hall"],
    [740.6, 526.3, 12.0, "E3 New Student Union"],
    [417.5, 554.7, 12.0, "S9 University Museum"],
    [334.9, 569.3, 20.0, "S14 Old Student Union"],
    [581.4, 454.7, 12.0, "S1-7 Science Library"],
    [794.6, 595.1, 8.0, "E2 Gaeshin Cultural Center"],
    [676.1, 432.9, 16.0, "E8-1 Engineering Hall"],
    [725.7, 360.9, 16.0, "E8-3 Construction Eng"],
    [657.4, 148.7, 40.0, "E8-10 Engineering Hall 5"],
    [707.1, 193.8, 16.0, "E8-6 Civil Engineering"],
    [867.2, 785.6, 4.0, "N21 Eunhasu Cafeteria"],
    [663.1, 299.3, 16.0, "E8-7 Engineering College Hall"],
    [549.3, 552.4, 16.0, "S1-1 Natural Science Main"],
    [565.2, 479.4, 12.0, "S1-2 Natural Science 2"],
    [566.7, 434.2, 12.0, "S1-3 Natural Science 3"],
    [402.8, 729.4, 20.0, "N11 Joint Lab Building"],
    [889.2, 494.4, 16.0, "Glocal Sports Center"],
    [756.4, 288.7, 8.0, "E8-4 Workshop 1"],
    [742.9, 245.7, 4.0, "E8-5 Workshop 2"],
    [871.2, 312.4, 16.0, "E7-3 Medicine 2"],
    [928.7, 244.3, 16.0, "E7-1 Medicine 1"],
    [904.9, 205.5, 28.0, "H3 Clinical Research"],
    [909.1, 843.7, 12.0, "N20-1 Human Ecology"],
    [716.7, 1013.7, 44.0, "Gyeyeongwon Dorm"],
    [704.6, 957.4, 20.0, "Gaecheok Hall"],
    [633.5, 963.2, 8.0, "Gaeseongjae Dorm"],
    [466.0, 1026.7, 12.0, "N5 Lifelong Education"],
    [442.3, 1078.5, 12.0, "N6 Talent Development"],
    [410.7, 1076.8, 20.0, "N4 Industry Cooperation"],
    [-16.0, 461.6, 12.0, "S17-7 Yanghyeonjae Dorm Office"],
    [33.9, 465.5, 12.0, "S17-6 Deungyong Hall"],
    [-17.8, 498.6, 12.0, "S17-5 Cheongun Hall"],
    [1000.4, 479.6, 12.0, "E5 ROTC"],
    [1066.6, 449.9, 8.0, "E4-3 Sub Gymnasium"],
    [786.7, 495.2, 12.0, "E3-1 NH Hall"],
    [841.2, 862.3, 8.0, "N19 2nd Main Building"],
    [777.6, 194.5, 12.0, "E8-8 Engineering Support"],
    [473.4, 1103.1, 12.0, "N7 Hyeongseol Hall"],
    [534.0, 1140.2, 4.0, "N8 Childcare Teacher Edu"],
    [584.4, 1161.1, 8.0, "N9 International 3"],
    [494.4, 379.1, 12.0, "Observatory"],
    [655.0, 599.8, 12.0, "N12 Central Library"],
    [646.8, 391.9, 8.0, "E8-2 Joint Lecture Hall"],
    [1050.0, 405.6, 12.0, "E4-2 Stadium Stand"],
    [916.9, 685.8, 16.0, "E1-1 Education Lab"],
    [879.1, 637.4, 16.0, "E1-2 Education Lecture Hall"],
    [319.6, 1023.8, 32.0, "N2 Law School"],
    [804.7, 913.9, 12.0, "N18 Law Hall"],
    [766.5, 130.1, 56.0, "Yeji Hall"],
    [823.0, 166.2, 56.0, "Inui Hall"],
]
codes_only = "--codes-only" in sys.argv
cl = carla.Client("localhost", 2000); cl.set_timeout(20.0)
w = cl.get_world(); w.wait_for_tick(10.0)
print(f"{len(LABELS)} building labels. Ctrl+C to stop", flush=True)
try:
    while True:
        for x, y, top, text in LABELS:
            t = text.split(" ")[0] if (codes_only and text[:1] in "NESH" and text[1:2].isdigit()) else text
            w.debug.draw_string(carla.Location(x, -y, top + 4.0), t, draw_shadow=True,
                                color=carla.Color(255, 255, 255), life_time=15.0)
        for _ in range(10):
            w.wait_for_tick(5.0); time.sleep(1.0)
except KeyboardInterrupt:
    print("stopped (labels fade in 15 s)")
