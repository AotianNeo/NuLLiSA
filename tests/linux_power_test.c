#include "linux_power.h"
#include <assert.h>
#include <sys/stat.h>

static void put(const char *path, const char *value) {
    FILE *f=fopen(path,"w");
    assert(f && fputs(value,f)>=0 && !fclose(f));
}

int main(void) {
    unsetenv("CHIMERA_BATT_MOCK");
    PowerSupply s=linux_supply(".");
    assert(!s.present && s.online);
    assert(!mkdir("BAT0",0700) && !mkdir("AC",0700));
    put("AC/uevent","POWER_SUPPLY_TYPE=Mains\nPOWER_SUPPLY_ONLINE=0\n");
    put("BAT0/uevent","POWER_SUPPLY_TYPE=Battery\nPOWER_SUPPLY_STATUS=Discharging\nPOWER_SUPPLY_CAPACITY=72\n");
    put("BAT0/voltage_now","11000000");
    put("BAT0/voltage_min_design","12000000");
    put("BAT0/current_now","1000000");
    put("BAT0/charge_full_design","5000000");
    put("BAT0/charge_full","4000000");
    s=linux_supply(".");
    assert(s.present==3 && !s.online && s.state==1 && s.rate==11000);
    assert(s.design==60000 && s.full==48000 && s.remaining==34560);
    put("AC/uevent","POWER_SUPPLY_TYPE=Mains\nPOWER_SUPPLY_ONLINE=1\n");
    put("BAT0/energy_now","41000000");
    put("BAT0/power_now","1100000");
    s=linux_supply(".");
    assert(s.online && s.remaining==41000 && s.rate==1100);
    puts("sysfs energy, charge and AC PASS");
}
