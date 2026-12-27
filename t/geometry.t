use strict;
use warnings;
use Test::More;
use FindBin;
use lib "$FindBin::Bin/..";
use BiciCalc;

*rad = \&BiciCalc::deg2rad;
my %default = %BiciCalc::input;

sub near { my ($got, $want, $name) = @_;
    ok(abs($got - $want) < 1e-6, $name) or diag("got $got, expected $want") }
sub dist { sqrt(($_[0][0]-$_[1][0])**2 + ($_[0][1]-$_[1][1])**2) }
# distance from point to the line through $p at $deg from horizontal, leaning back
sub off_axis { my ($q, $p, $deg) = @_;
    abs(($q->[0]-$p->[0]) * sin(rad($deg)) + ($q->[1]-$p->[1]) * cos(rad($deg))) }

my %cases = (
    default  => {},
    sloping  => { top_tube_slope => 6, seat_tube_length => 500 },
    mixed    => { head_tube_angle => 71.5, seat_tube_angle => 74, seat_tube_measure => 'ctc',
                  seat_tube_length => 520, top_tube_length => 545, fork_rake => 55 },
    vertical => { head_tube_angle => 90, seat_tube_angle => 90 },
);

for my $name (sort keys %cases) {
    %BiciCalc::input = (%default, %{ $cases{$name} });
    my %i = %BiciCalc::input;
    my $c = BiciCalc::calc_all();
    my $n = $c->{node};

    # The finished layout must measure what was asked for
    near(dist($n->{tt_st}, $n->{tt_ht}), $i{top_tube_length}, "$name: top tube length");
    near(dist($n->{ht_top}, $n->{ht_bottom}), $i{head_tube_length}, "$name: head tube length");
    near(dist($n->{bb}, $n->{rear_axle}), $i{chainstay_length}, "$name: chainstay length");
    near(dist($n->{front_axle}, $n->{crown_race}), $i{fork_length}, "$name: fork length");
    near(off_axis($n->{front_axle}, $n->{ht_top}, $i{head_tube_angle}), $i{fork_rake}, "$name: rake");
    near($n->{front_axle}[1], $n->{rear_axle}[1], "$name: axles level");
    near(off_axis($n->{$_}, $n->{ht_top}, $i{head_tube_angle}), 0, "$name: $_ on steering axis")
        for qw(tt_ht dt_ht ht_bottom crown_race);

    # Trail measured on the drawing: axis at ground level minus contact point
    my $ground = -$c->{bb_height};
    my $axis_x = $n->{ht_top}[0] + ($n->{ht_top}[1] - $ground)
               * cos(rad($i{head_tube_angle})) / sin(rad($i{head_tube_angle}));
    near($axis_x - $n->{front_axle}[0], $c->{trail}, "$name: trail");

    # The main triangle's four inside angles
    my $j = $c->{joint_angle};
    near($j->{tt_st} + $j->{tt_ht} + $j->{dt_ht} + $j->{st_dt}, 360, "$name: angles add to 360");

    # Miters against the closed formula for two tubes crossing at angle q:
    # (sqrt(R^2 - r^2 sin^2 f) + r cos f cos q) / sin q
    my ($r, $R) = ($i{top_tube_od} / 2, $i{seat_tube_od} / 2);
    my $q = rad(180 - $j->{tt_st});
    near($_->{setback}, (sqrt($R**2 - ($r * sin(rad($_->{angle})))**2)
         + $r * cos(rad($_->{angle})) * cos($q)) / sin($q), "$name: TT/ST miter at $_->{angle}")
        for @{ $c->{template}{top_tube}{st} };
    # and square to the shell, whose axis runs across the frame
    near($_->{setback}, sqrt(($i{bb_shell_od}/2)**2 - ($i{seat_tube_od}/2 * cos(rad($_->{angle})))**2),
         "$name: ST/BB miter at $_->{angle}") for @{ $c->{template}{seat_tube}{bb} };
}

# Hand-checkable: vertical axes, level top tube
{
    my $c = \%BiciCalc::calc;    # 'vertical' ran last
    near($c->{wheelbase}, 560 + 45 + sqrt(415**2 - 70**2), 'vertical: wheelbase');
    near($c->{seat_tube_ctc}, 570 - 12.7, 'vertical: ctc');
    near($c->{cut}{top_tube}{line_0}, 560 - 14.3 - 15.9, 'vertical: TT length on top');
}

# The blank must reach the tips, wherever they fall around the tube
{
    %BiciCalc::input = %default;
    my $c = BiciCalc::calc_all();
    my $tip = sub { my ($R, $q) = (@_); my $min = 1e9;
        for my $f (map { $_ / 100 } 0 .. 36000) {
            my $s = (sqrt($R**2 - (12.7 * sin(rad($f)))**2) + 12.7 * cos(rad($f)) * cos(rad($q))) / sin(rad($q));
            $min = $s if $s < $min;
        } $min };
    my $want = 560 - $tip->(14.3, 73) - $tip->(15.9, 73);
    ok(abs($c->{cut}{top_tube}{blank} - $want) < 0.01, 'top tube blank reaches both tips');
}

# Lower edge of the down tube leaves the requested head tube below it
{
    %BiciCalc::input = %default;
    my $c = BiciCalc::calc_all();
    my $a = rad($c->{dt_angle});
    my $s = $c->{template}{down_tube}{ht}[180 / $BiciCalc::TEMPLATE_STEP]{setback};
    my $len = $c->{cut}{down_tube}{centerline} - $s;
    my $p = [ $len * cos($a) + 15.9 * sin($a), $len * sin($a) - 15.9 * cos($a) ];
    my $b = $c->{node}{ht_bottom};
    my $h = rad(73);
    near(-($p->[0]-$b->[0]) * cos($h) + ($p->[1]-$b->[1]) * sin($h), 10, 'ht_lower_extension');
    is_deeply($c->{warnings}, [], 'no warnings for the example');

    $BiciCalc::input{head_tube_length} = 100;
    ok(@{ BiciCalc::calc_all()->{warnings} }, 'short head tube is reported');
    %BiciCalc::input = (%default, seat_tube_measure => 'xx');
    ok(!eval { BiciCalc::calc_all(); 1 }, 'bad seat_tube_measure is rejected');
}

done_testing();
