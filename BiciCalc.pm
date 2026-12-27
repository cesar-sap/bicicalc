package BiciCalc;

use strict;
use warnings;

# ---------------------------------------------------------------------------
# Conventions
#
#   mm and degrees. Side view, bicycle facing right.
#   Origin = BB center, X = forward, Y = up.
#   Frame angles are measured from the horizontal, as builders quote them. Both
#   the seat tube and the head tube lean BACK, so going up either one, X falls.
#
#   Tubes are straight centerlines meeting at nodes:
#     bb      BB center
#     tt_st   top tube / seat tube
#     tt_ht   top tube / head tube (on the steering axis)
#     dt_ht   down tube / head tube (on the steering axis)
#   The down tube and seat tube centerlines pass through the BB center.
# ---------------------------------------------------------------------------

our $PI = 4 * atan2(1, 1);

sub deg2rad { $_[0] * $PI / 180 }
sub rad2deg { $_[0] * 180 / $PI }
sub asin    { atan2($_[0], sqrt(1 - $_[0]**2)) }
sub acos    { atan2(sqrt(1 - $_[0]**2), $_[0]) }

# ---------------------------------------------------------------------------
# Input data (example values; replace with those of the actual build)
# ---------------------------------------------------------------------------
our %input = (
    # Wheel (front and rear assumed equal)
    wheel_rim_diameter  => 622,   # ETRTO bead seat diameter (622=700c, 584=650b, 559=26")
    tire_width          => 28,    # tire height taken equal to its width

    # Frame angles
    head_tube_angle     => 73.0,
    seat_tube_angle     => 73.0,

    # Frame dimensions
    head_tube_length    => 140,
    seat_tube_length    => 570,   # interpreted per seat_tube_measure
    seat_tube_measure   => 'ctt', # 'ctt' (BB center to top of top tube) or 'ctc'
    seat_tube_extension => 0,     # seat tube left above the ctt point
    top_tube_length     => 560,   # along the tube, center to center
    top_tube_slope      => 0,     # 0 = horizontal, positive = rises toward the head tube
    chainstay_length    => 415,   # BB center to rear axle center
    bb_drop             => 70,    # BB center below the axle line
    ht_lower_extension  => 10,    # head tube left below the down tube, on its rear face

    # Fork and headset
    fork_rake           => 45,    # perpendicular offset, steering axis to axle
    fork_length         => 370,   # straight line, axle center to crown race seat
    headset_stack_lower => 13,    # crown race seat to head tube bottom
    headset_stack_upper => 25,    # head tube top to steerer end

    # Rear triangle
    ss_height           => 490,   # vertical height above BB of the seatstay/seat tube node

    # Tube outer diameters
    head_tube_od        => 31.8,
    down_tube_od        => 31.8,
    top_tube_od         => 25.4,
    seat_tube_od        => 28.6,
    bb_shell_od         => 38.1,
    chainstay_od        => 22.2,
    seatstay_od         => 16.0,
);

# Points around the tube at which miter templates are given (30 deg apart = 12)
our $TEMPLATE_STEP = 30;

# ---------------------------------------------------------------------------
# Calculated data, rebuilt from scratch by calc_all()
#
#   node{name}          [x, y]
#   joint_angle{name}   angle between centerlines, inside the frame triangle
#   template{tube}{end} list of { angle, arc, setback }, see calc_miters
#   cut{tube}           lengths, see calc_cut_lengths
#   warnings            list of texts
# ---------------------------------------------------------------------------
our %calc;

# --- vector helpers --------------------------------------------------------

sub _dot   { my ($a, $b) = @_; my $s = 0; $s += $a->[$_] * $b->[$_] for 0 .. $#$a; $s }
sub _norm  { sqrt(_dot($_[0], $_[0])) }
sub _sub   { my ($a, $b) = @_; [ map { $a->[$_] - $b->[$_] } 0 .. $#$a ] }
sub _scale { my ($v, $k) = @_; [ map { $_ * $k } @$v ] }
sub _along { my ($p, $u, $d) = @_; [ map { $p->[$_] + $d * $u->[$_] } 0 .. $#$p ] }
sub _unit  { _scale($_[0], 1 / _norm($_[0])) }

sub _angle_between {
    my ($a, $b) = @_;
    my $c = _dot($a, $b) / (_norm($a) * _norm($b));
    $c =  1 if $c >  1;
    $c = -1 if $c < -1;
    return rad2deg(acos($c));
}

# Unit vectors: up the seat tube, up the head tube, top tube toward the front
sub _u_st { my $a = deg2rad($input{seat_tube_angle}); [ -cos($a), sin($a) ] }
sub _u_ht { my $a = deg2rad($input{head_tube_angle}); [ -cos($a), sin($a) ] }
sub _u_tt { my $a = deg2rad($input{top_tube_slope});  [  cos($a), sin($a) ] }

# ---------------------------------------------------------------------------
# Geometry. Each sub uses the results of the ones before it, see calc_all.
# ---------------------------------------------------------------------------

sub calc_wheel_radius {
    $calc{wheel_radius} = $input{wheel_rim_diameter} / 2 + $input{tire_width};
}

sub calc_bb_height {
    $calc{bb_height} = $calc{wheel_radius} - $input{bb_drop};
}

# The upper edge of the top tube is od/2 from its centerline, measured square to
# the top tube. Along the seat tube axis that becomes (od/2) / sin(joint angle).
sub calc_seat_tube {
    my $joint = deg2rad($input{seat_tube_angle} + $input{top_tube_slope});
    my $diff  = $input{top_tube_od} / 2 / sin($joint);

    my $measure = $input{seat_tube_measure};
    if ($measure eq 'ctt') {
        $calc{seat_tube_ctt} = $input{seat_tube_length};
        $calc{seat_tube_ctc} = $input{seat_tube_length} - $diff;
    } elsif ($measure eq 'ctc') {
        $calc{seat_tube_ctc} = $input{seat_tube_length};
        $calc{seat_tube_ctt} = $input{seat_tube_length} + $diff;
    } else {
        die "seat_tube_measure must be 'ctt' or 'ctc', not '$measure'\n";
    }
}

# Steering axis, front axle and fork.
#
# The axis passes through tt_ht at the head angle. The front axle is on the axle
# line (Y = bb_drop) and fork_rake ahead of the axis: that fixes its position.
# Going back up the axis by the fork length and the lower headset stack gives
# the bottom of the head tube.
sub calc_front_end {
    my ($u, $drop, $rake) = (_u_ht(), $input{bb_drop}, $input{fork_rake});
    my $ahead = [ $u->[1], -$u->[0] ];    # square to the axis, toward the front

    die "fork_length must be greater than fork_rake\n" if $input{fork_length} <= $rake;

    my $node = $calc{node} = { bb => [0, 0] };
    $node->{tt_st} = _along($node->{bb}, _u_st(), $calc{seat_tube_ctc});
    $node->{tt_ht} = _along($node->{tt_st}, _u_tt(), $input{top_tube_length});

    # Distance down the axis from tt_ht to the point square to the axle
    my $down = ($node->{tt_ht}[1] + $rake * $ahead->[1] - $drop) / $u->[1];
    my $foot = _along($node->{tt_ht}, $u, -$down);

    $node->{front_axle} = _along($foot, $ahead, $rake);
    $node->{rear_axle}  = [ -sqrt($input{chainstay_length}**2 - $drop**2), $drop ];

    $calc{fork_axis_length} = sqrt($input{fork_length}**2 - $rake**2);
    $node->{crown_race} = _along($foot, $u, $calc{fork_axis_length});
    $node->{ht_bottom}  = _along($node->{crown_race}, $u, $input{headset_stack_lower});
    $node->{ht_top}     = _along($node->{ht_bottom},  $u, $input{head_tube_length});

    $calc{steerer_length} = $input{headset_stack_lower} + $input{head_tube_length}
                          + $input{headset_stack_upper};

    # Tire top to crown race seat. The crown's own height must come out of this.
    $calc{crown_race_clearance} = $input{fork_length} - $calc{wheel_radius};
}

sub calc_trail {
    my $a = deg2rad($input{head_tube_angle});
    $calc{trail} = ($calc{wheel_radius} * cos($a) - $input{fork_rake}) / sin($a);
    $calc{mechanical_trail} = $calc{trail} * sin($a);
    $calc{wheel_flop}       = $calc{trail} * sin($a) * cos($a);
}

sub calc_frame_dimensions {
    my $n = $calc{node};
    $calc{wheelbase}    = $n->{front_axle}[0] - $n->{rear_axle}[0];
    $calc{front_center} = _norm($n->{front_axle});
    $calc{stack}        = $n->{ht_top}[1];
    $calc{reach}        = $n->{ht_top}[0];

    # Horizontal, from tt_ht back to the seat tube axis
    my $a = deg2rad($input{seat_tube_angle});
    $calc{effective_top_tube} = $n->{tt_ht}[0] + $n->{tt_ht}[1] * cos($a) / sin($a);
}

# Down tube. Its lower edge touches the rear face of the head tube at point q,
# ht_lower_extension above the bottom. The centerline goes through the BB center
# and passes q at od/2.
sub calc_down_tube {
    my $u    = _u_ht();
    my $n    = $calc{node};
    my $rear = [ -$u->[1], $u->[0] ];
    my $q    = _along($n->{ht_bottom}, $u, $input{ht_lower_extension});
    $q       = _along($q, $rear, $input{head_tube_od} / 2);

    my $angle = atan2($q->[1], $q->[0]) + asin($input{down_tube_od} / 2 / _norm($q));
    my $dir   = [ cos($angle), sin($angle) ];

    # Intersection with the steering axis: both sides equal, square to the axis
    my $len = _dot($n->{ht_bottom}, $rear) / _dot($dir, $rear);
    $n->{dt_ht}     = _scale($dir, $len);
    $calc{dt_angle} = rad2deg($angle);
}

# Seatstay centerline, in side view
sub calc_seatstay {
    my $n = $calc{node};
    my $u = _u_st();
    $n->{ss_st} = _scale($u, $input{ss_height} / $u->[1]);
    $calc{seatstay_length} = _norm(_sub($n->{rear_axle}, $n->{ss_st}));
}

sub calc_joint_angles {
    my $n   = $calc{node};
    my $at  = sub {
        my ($joint, $p, $q) = map { $n->{$_} } @_;
        return _angle_between(_sub($p, $joint), _sub($q, $joint));
    };
    $calc{joint_angle} = {
        tt_st => $at->('tt_st', 'tt_ht', 'bb'),
        tt_ht => $at->('tt_ht', 'tt_st', 'ht_bottom'),
        dt_ht => $at->('dt_ht', 'bb', 'ht_top'),
        st_dt => $at->('bb', 'tt_st', 'dt_ht'),
        st_cs => $at->('bb', 'tt_st', 'rear_axle'),
        ss_st => $at->('ss_st', 'rear_axle', 'bb'),
        ss_cs => $at->('rear_axle', 'ss_st', 'bb'),
    };
}

# ---------------------------------------------------------------------------
# Miters
# ---------------------------------------------------------------------------

# Setback: how far from the node, along the tube being cut, a line on its surface
# meets the other tube.
#
# A point on that line is  P(s) = r*n + s*a   (node = origin, a = tube axis
# leaving the joint, n = direction from the axis to the line, square to a).
# It is on the other tube, of radius R and axis p, when its distance to p is R:
#     |P|^2 - (P.p)^2 = R^2
# which is a quadratic in s; the outer solution is the visible joint.
# Returns undef where the line passes beside the other tube.
sub miter_setback {
    my ($r, $a, $n, $R, $p) = @_;
    my ($ap, $np) = (_dot($a, $p), _dot($n, $p));
    my $A = 1 - $ap**2;
    my $B = -$r * $np * $ap;                    # half of the linear term
    my $C = $r**2 * (1 - $np**2) - $R**2;
    my $D = $B**2 - $A * $C;
    return undef if $D < -1e-9;
    $D = 0 if $D < 0;
    return (-$B + sqrt($D)) / $A;
}

# Template of one tube end against one or more tubes meeting at the same node.
#   $dir     2D direction of the tube, leaving the joint
#   $ref     2D direction, square to the tube, of the 0 deg line
#   @others  [ od, 3D axis ]
# With several tubes, the one met first (largest setback) makes the cut.
sub _template {
    my ($od, $dir, $ref, @others) = @_;
    my $r = $od / 2;
    my $a = [ @$dir, 0 ];
    my @points;
    for (my $deg = 0; $deg < 360; $deg += $TEMPLATE_STEP) {
        my $phi = deg2rad($deg);
        my $n   = [ $ref->[0] * cos($phi), $ref->[1] * cos($phi), sin($phi) ];
        my $max;
        for my $o (@others) {
            my $s = miter_setback($r, $a, $n, $o->[0] / 2, $o->[1]);
            $max = $s if defined $s && (!defined $max || $s > $max);
        }
        die "Cannot miter a $od mm tube: it is wider than the tube it meets\n"
            unless defined $max;
        push @points, { angle => $deg, arc => $r * $phi, setback => $max };
    }
    return \@points;
}

# Templates for wrapping on the outside of the tube:
#   angle    position around the tube
#   arc      the same, as distance along the paper
#   setback  distance from the node to the cut, along the tube
# The 0 deg line is the top of the top tube and down tube, and the front of the
# seat tube. It is the same line at both ends, so it keeps the cuts in phase.
sub calc_miters { $calc{template} = _templates() }

sub _templates {
    my ($st, $ht) = (_u_st(), _u_ht());
    my $tt = _u_tt();
    my $dt = _unit($calc{node}{dt_ht});
    my $up = sub { [ -$_[0][1], $_[0][0] ] };
    my $back = sub { _scale($_[0], -1) };

    my $shell = [ $input{bb_shell_od},  [ 0, 0, 1 ] ];
    my $seat  = [ $input{seat_tube_od}, [ @$st, 0 ] ];
    my $head  = [ $input{head_tube_od}, [ @$ht, 0 ] ];

    return {
        top_tube => {
            st => _template($input{top_tube_od}, $tt,           $up->($tt), $seat),
            ht => _template($input{top_tube_od}, $back->($tt),  $up->($tt), $head),
        },
        down_tube => {
            # mitered to the shell and to the seat tube already in place
            bb => _template($input{down_tube_od}, $dt,          $up->($dt), $shell, $seat),
            ht => _template($input{down_tube_od}, $back->($dt), $up->($dt), $head),
        },
        seat_tube => {
            bb => _template($input{seat_tube_od}, $st, [ $st->[1], -$st->[0] ], $shell),
        },
    };
}

# Lengths of each main tube:
#   centerline  node to node
#   blank       shortest piece the finished tube can be cut from (tip to tip)
#   line_0      finished length along the 0 deg line
#   line_180    finished length along the opposite line
sub calc_cut_lengths {
    my $n = $calc{node};
    # Every degree, so that the tips are not missed between template points
    my $t = do { local $TEMPLATE_STEP = 1; _templates() };
    my $square = [ map { { setback => 0 } } @{ $t->{seat_tube}{bb} } ];

    my $lengths = sub {
        my ($centerline, $end1, $end2) = @_;
        my ($min1, $min2) = map { (sort { $a <=> $b } map { $_->{setback} } @$_)[0] } $end1, $end2;
        my $half = @$end1 / 2;
        return {
            centerline => $centerline,
            blank      => $centerline - $min1 - $min2,
            line_0     => $centerline - $end1->[0]{setback}     - $end2->[0]{setback},
            line_180   => $centerline - $end1->[$half]{setback} - $end2->[$half]{setback},
        };
    };

    $calc{cut} = {
        top_tube  => $lengths->($input{top_tube_length}, @{ $t->{top_tube} }{qw(st ht)}),
        down_tube => $lengths->(_norm($n->{dt_ht}),      @{ $t->{down_tube} }{qw(bb ht)}),
        seat_tube => $lengths->($calc{seat_tube_ctt} + $input{seat_tube_extension},
                                $t->{seat_tube}{bb}, $square),
    };
}

# Head tube left above the top tube, on its rear face, and room between tubes
sub calc_head_tube_fit {
    my $u    = _u_ht();
    my $n    = $calc{node};
    my $tt   = _u_tt();
    my $r    = $input{top_tube_od} / 2;
    my $face = sub {    # height on the axis where a top tube edge meets the rear face
        my ($side, $line) = @_;
        my $edge = _along($n->{tt_ht}, [ -$tt->[1], $tt->[0] ], $side * $r);
        my $s    = $calc{template}{top_tube}{ht}[$line]{setback};
        return _dot(_along($edge, $tt, -$s), $u);
    };
    my $half = @{ $calc{template}{top_tube}{ht} } / 2;

    my $dt   = _unit($n->{dt_ht});
    my $edge = _along($n->{dt_ht}, [ -$dt->[1], $dt->[0] ], $input{down_tube_od} / 2);
    my $dt_upper = _dot(_along($edge, $dt, -$calc{template}{down_tube}{ht}[0]{setback}), $u);

    $calc{ht_upper_extension} = _dot($n->{ht_top}, $u) - $face->(1, 0);
    $calc{ht_tube_gap}        = $face->(-1, $half) - $dt_upper;

    push @{ $calc{warnings} }, 'Head tube too short: the top tube sticks out above it'
        if $calc{ht_upper_extension} < 0;
    push @{ $calc{warnings} }, 'Top tube and down tube overlap at the head tube'
        if $calc{ht_tube_gap} < 0;
}

sub calc_all {
    %calc = (warnings => []);
    calc_wheel_radius();
    calc_bb_height();
    calc_seat_tube();
    calc_front_end();
    calc_trail();
    calc_frame_dimensions();
    calc_down_tube();
    calc_seatstay();
    calc_joint_angles();
    calc_miters();
    calc_cut_lengths();
    calc_head_tube_fit();
    return \%calc;
}

1;
