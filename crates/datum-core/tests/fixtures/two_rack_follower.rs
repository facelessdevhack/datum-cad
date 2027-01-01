fn two_rack_follower() -> String {
    // The carrier of the differential rolls a third rack. Both input pinions
    // run on the same curved path. The flag is rigid with the output rack.
    include_str!("gear_differential.datum")
        .replace("path_line(50mm)", "path_line(10mm)")
        .replace("path, 20mm, 120mm);", "path, 20mm, 23mm);")
        .replace("let carrier = up(cut(arm,", "let output = cog(10, 18deg, 4mm, 40mm);
    let carrier = up(cut(fuse(arm, round(6mm, 37mm, 41mm), output),")
        .replace("    emit assembly(track, car, left, right, carrier, one, two);",
        "    let follower = rack_along(path, 1mm, 20deg, 4mm, (5.5mm, 42mm), (-1, 0), 20mm, 130mm);
    rail_along(follower, provide(car.out, pin, frame), path, 20mm, 25mm);
    rack_drive(follower, output);
    let flag = on_path(move(box(2mm, 2mm, 2mm), 7.75mm, 41mm, 0mm), path, 30mm);
    glue(provide(follower.post, pin, frame), provide(flag.foot, pin, frame));
    emit assembly(track, car, left, right, carrier, one, two, follower, flag);")
}
