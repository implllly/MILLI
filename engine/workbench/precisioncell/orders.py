"""Independent work orders for articulated and constrained assembly stations."""
def extend(task):
    task('ring_to_middle','hanoi','place:small:B',
         '把最小的红环从白柱移到中间的黄柱。|将顶层红环套到黄色柱位。',
         'Move the small red ring from white to the middle yellow peg.|Fit the top red disk over the yellow peg.')
    task('ring_to_end','hanoi','place:small:C',
         '把最小红环放到绿柱上。|把最上方的红盘从白柱移到绿色柱位。',
         'Slip the small red ring over the green peg.|Take the red disk off white and place it on green.')
    task('move_medium','hanoi','place:medium:C',
         '把蓝色中环从白柱转移到绿柱。|把蓝环取下套到绿色柱位，不动红盘。',
         'Move the medium blue disk from white to green.|Fit blue on the green peg without moving red.',initial='one')
    task('move_large','hanoi','place:large:C',
         '把最大的银色环从白柱移到绿柱。|不动中柱上的两片，将大环移到绿柱。',
         'Move the large silver disk from white to green.|Leave the two middle disks in place and transfer silver to the green peg.',initial='two')
    task('finish_stack','hanoi','place:small:top_medium',
         '把红环叠到绿柱的蓝环上。|取红盘，完成绿柱上的三层圆盘。',
         'Finish the green stack by placing red on blue.|Slide the top red disk onto the blue disk on green.',initial='last')
    task('two_rings','hanoi','place:small:B place:medium:C place:small:top_medium',
         '借用黄柱，把白柱顶的两个环移到绿柱，大环留在原位。|先红至黄，蓝至绿，再把红环叠到蓝环上。',
         'Use yellow to move the top two disks to green. Leave silver on white.|Move red to yellow, blue to green, then put red on blue.',held=True)
    task('hanoi_three','hanoi','place:small:C place:medium:B place:small:top_medium place:large:C place:small:A place:medium:top_large place:small:top_medium',
         '将整塔从白柱移到绿柱。每次只取一片，大盘不能压小盘，七步完成。|以黄柱作辅助，按汉诺塔规则用七步把三片都挪到绿柱。',
         'Transfer the whole tower from white to green in seven moves, never placing a larger disk on a smaller disk.|Solve the three-disk Hanoi puzzle from white to green using yellow, one disk per move.',held=True)

    task('open_lid','case','hinge:cover:up',
         '抓住把手把铰链盒盖掀开。|提起圆把手，让盒盖保持打开。',
         'Lift the handle to open the hinged lid.|Raise the round grip until the lid stays open.')
    task('close_lid','case','hinge:cover:down',
         '握住把手放下盒盖。|把带铰链的盖子关好。',
         'Lower the hinged lid by the handle.|Grasp the knob and shut the case.',initial='open')
    task('load_case','case','place:chip:case_slot',
         '把绿色模块放到打开的盒子中。|将绿色件装进盒内的白框。',
         'Place the green module inside the open case.|Set the green part within the white outline inside the box.',initial='open')
    task('unload_case','case','place:chip:home_chip',
         '从打开的盒子中取出模块，放回绿框。|把绿件移出盒子并放到绿标。',
         'Take the module from the case and put it in the green outline.|Return the green part to its mark outside the open box.',initial='loaded')
    task('pack_case','case','hinge:cover:up place:chip:case_slot hinge:cover:down',
         '掀盖、放入绿件，最后放下盒盖。|打开盒子，把绿色模块放进去，再盖好。',
         'Open the case, pack the green module inside and close it.|Lift the lid, stow the green part, then lower the lid.',held=True)
    task('unpack_case','case','hinge:cover:up place:chip:home_chip hinge:cover:down',
         '打开盒子，取出模块放回绿框，合上盖子。|先掀盖，取绿件归位，再关盒。',
         'Open the case, put the module on the green mark and close the lid.|Lift the cover, return the green part to its outline and close the case.',initial='stored',held=True)

    task('lead_to_blue','harness','place:plug:blue_bay',
         '把线束的橙色接头放进蓝色接头座。|提起带线插头并落入蓝框，另一端保持固定。',
         'Seat the tethered orange connector in the blue dock.|Pick up the wired plug and place it inside the blue frame.')
    task('lead_to_red','harness','place:plug:red_bay',
         '将橙色线束接头放进红框。|把带线插头接到红色座位。',
         'Fit the orange cable end into the red dock.|Move the tethered connector into the red frame.')
    task('lead_exchange','harness','place:plug:blue_bay place:plug:red_bay',
         '先把接头放入蓝座并松手，再换到红座。|把带线插头先接蓝位，放手后再接红位。',
         'Dock the plug in blue, release, then transfer it to red.|Seat the cable end in blue before picking it up again and docking in red.',held=True)
    task('lead_inspection','harness','place:plug:red_bay place:plug:home_plug',
         '把接头放在红座上，放手检查，再放回白色起始框。|先试放红座，再取下放回白框。',
         'Test the red dock, release the plug, then return it to the white start.|Seat the connector in red before putting it back in the white outline.',held=True)
