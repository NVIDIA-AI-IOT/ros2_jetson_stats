# Copyright (C) 2020, Raffaello Bonghi <raffaello@rnext.it>
# All rights reserved
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor the names of its contributors
#    may be used to endorse or promote products derived from this software
#    without specific prior written permission.

from ros2_jetson_stats.utils import gpu_status


def test_gpu_status_reports_current_frequency():
    """gpu_status should report freq['cur'] like cpu_status and emc_status."""
    gpu = {
        'type': 'integrated',
        'status': {'load': 45},
        'freq': {'cur': 1234567, 'min': 1000000, 'max': 1500000}
    }
    status = gpu_status('hardware_id', 'gpu0', gpu)
    values = {kv.key: kv.value for kv in status.values}
    assert values['Freq'] == '1234567'
    assert values['Val'] == '45'
