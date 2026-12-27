#!/usr/bin/perl
# Prints every result for the example input. The checks are in t/geometry.t
use strict;
use warnings;
use FindBin;
use lib $FindBin::Bin;
use BiciCalc;

my $c = BiciCalc::calc_all();

print "--- Geometry (mm) ---\n";
printf "%-22s %8.2f\n", $_, $c->{$_} for qw(
    wheel_radius bb_height seat_tube_ctt seat_tube_ctc effective_top_tube
    stack reach front_center wheelbase seatstay_length
    ht_upper_extension ht_tube_gap);

print "\n--- Fork (mm) ---\n";
printf "%-22s %8.2f\n", $_, $c->{$_} for qw(
    trail mechanical_trail wheel_flop fork_axis_length steerer_length crown_race_clearance);

print "\n--- Angles (deg) ---\n";
printf "%-22s %8.2f\n", 'dt_angle', $c->{dt_angle};
printf "%-22s %8.2f\n", $_, $c->{joint_angle}{$_} for sort keys %{ $c->{joint_angle} };

print "\n--- Cut lengths (mm) ---\n";
printf "%-12s %10s %10s %10s %10s\n", '', qw(centerline blank line_0 line_180);
for my $tube (qw(top_tube down_tube seat_tube)) {
    printf "%-12s %10.2f %10.2f %10.2f %10.2f\n", $tube,
        @{ $c->{cut}{$tube} }{qw(centerline blank line_0 line_180)};
}

print "\n--- Miter templates: setback from node (mm) ---\n";
for my $tube (qw(top_tube down_tube seat_tube)) {
    for my $end (sort keys %{ $c->{template}{$tube} }) {
        my $t = $c->{template}{$tube}{$end};
        print "$tube at $end\n";
        printf "  %-8s" . ' %6.1f' x @$t . "\n", 'angle',   map { $_->{angle} }   @$t;
        printf "  %-8s" . ' %6.1f' x @$t . "\n", 'arc',     map { $_->{arc} }     @$t;
        printf "  %-8s" . ' %6.1f' x @$t . "\n", 'setback', map { $_->{setback} } @$t;
    }
}

print "\nWARNING: $_\n" for @{ $c->{warnings} };
