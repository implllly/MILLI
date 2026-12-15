"""Bilingual work orders. The scorer reads events, the actor receives one instruction."""
from dataclasses import dataclass
from types import MappingProxyType
import hashlib
import numpy as np
@dataclass(frozen=True)
class Goal:
    op:str
    part:str
    dest:str
    def __str__(self): return f"{self.op}({self.part},{self.dest})"

@dataclass(frozen=True)
class Task:
    name:str
    scene:str
    goals:tuple
    zh:tuple
    en:tuple
    initial:str=''
    held:bool=False
    def instruction(self,lang="zh",paraphrase=False):
        if lang not in ('en','zh'): raise ValueError(lang)
        return (self.en if lang=='en' else self.zh)[int(paraphrase)]
    @property
    def horizon(self): return 185+180*len(self.goals)
_TASKS={}
def task(name,scene,program,z,e,*,initial='',held=False):
    assert name not in _TASKS
    goals=tuple(Goal(*g.split(':'))for g in program.split())
    zh=tuple(z.split('|'));en=tuple(e.split('|'))
    assert len(zh)==len(en)==2
    _TASKS[name]=Task(name,scene,goals,zh,en,initial,held)
task("red_to_square","sort","place:red:square",
     "把红色方块放到白框里，另外两件别动。|只取红块，放入方形白框。",
     "Put the red block in the white square. Leave the others alone.|Move only the red part to the square outlined in white.")
task("cap_to_circle","sort","place:blue:circle",
     "把蓝色圆盖放到圆圈里。|将蓝盖移至圆形标记内。",
     "Place the blue cap inside the circle.|Move the round blue piece into the circular mark.")
task("nut_to_tray","sort","place:gold:tray",
     "把黄铜六角件放进零件盘。|捡起金色螺母，放进带边的小盘。",
     "Put the brass hex nut into the tray.|Lift the gold nut into the rimmed parts bin.")
task("red_to_tray","sort","place:red:tray",
     "将红色方块放进零件盘。|取红块，存到带边的小盘中。",
     "Put the red block into the tray.|Store the red part in the rimmed bin.")
task("cap_to_square","sort","place:blue:square",
     "把蓝色圆盖移到白框内。|白色方框里放蓝盖。",
     "Move the blue cap into the white square.|Place the blue disk inside the square outline.")
task("kit_three","sort","place:gold:tray place:red:square place:blue:circle",
     "先收螺母入盘，再把红块放进白框，最后把蓝盖放到圆圈里。|按螺母、红块、蓝盖的顺序，分别放到盘、方框和圆圈中。",
     "Bin the nut, put red in the square, then blue in the circle.|Pack the nut before sorting red into the square and blue into the circle, in order.")
task("exchange_parts","sort","place:red:square place:blue:home_red place:red:home_blue",
     "以白框为中转位，交换红块和蓝盖的位置。先移动红块。|红块暂放白框，蓝盖移到红块原位，再将红块放到蓝盖原位。",
     "Swap red and blue using the white square as a buffer. Move red first.|Park red in the square, put blue where red was, then red where blue was.",held=True)
task("kit_override","sort","place:blue:square place:gold:circle place:red:tray",
     "依次把蓝盖、螺母、红块放进白框、圆圈和盘里。|蓝盖先放方框，再让螺母进圆圈，最后把红块装盘。",
     "Put blue in the square, gold in the circle and red in the bin, in that order.|Place the cap in the square, then the nut in the circle and the red part in the tray.",held=True)
task("clear_tray","sort","place:gold:home_gold place:blue:home_blue place:red:home_red",
     "按金、蓝、红顺序清空盘、圆圈与白框，把三个零件放回同色底标。|依次归还螺母、圆盖和方块，底标颜色须匹配。",
     "Unpack gold, blue and red, in order, onto their matching color marks.|Return the nut, cap and block to their colored marks in that order.",initial="packed")
task("stack_red","tower","place:red:top_blue",
     "把红块叠到蓝块上。|蓝块做底，红块放上去。",
     "Stack red on blue.|Use the blue block as the base for the red one.")
task("stack_blue","tower","place:blue:top_red",
     "把蓝块叠到红块上。|以红块为底，在上面放蓝块。",
     "Stack blue on red.|Put the blue cube on top of the red one.")
task("tower_three","tower","place:blue:top_green place:red:top_blue",
     "搭一座从下往上绿、蓝、红的塔。|先把蓝块放到绿块上，再盖上红块。",
     "Build a tower with green at the bottom, blue in the middle and red on top.|Stack blue on green, then red on blue.")
task("unstack","tower","place:red:home_red place:blue:home_blue",
     "把塔顶的红块和中间的蓝块依次放回同色标记。|拆塔，先归位红块，再归位蓝块，保留绿块。",
     "Dismantle the tower. Return red then blue to their matching marks.|Unstack the top two pieces in order onto the red and blue pads.",initial="tower")
task("invert_stack","tower","place:red:home_red place:blue:top_red place:green:top_blue",
     "倒转这座塔，底层红块放在红标上，中间蓝块，顶部绿块。|拆下红块放回红标，再在上面依次叠蓝、绿。",
     "Invert the tower on the red mark, with blue in the middle and green on top.|Return red to its mark, stack blue on red, then green on blue.",initial="tower",held=True)
task("bridge_cap","bridge","place:beam:span",
     "把横梁架在两根立柱上，要同时压住两端。|用长条跨接两座桥墩，两端都要有支撑。",
     "Rest the beam across both pillars.|Span the two supports with the long bar. Both ends must bear weight.")
task("build_bridge","bridge","place:red:west place:blue:east place:beam:span",
     "先把红色桥墩放到红标，再把蓝墩放到蓝标，最后架横梁。|按红、蓝顺序安放两墩，再让长条横跨两端。",
     "Set the red pier on red, then blue on blue, then lay the beam across them.|Install red and blue pillars on their marks in order before spanning both with the beam.",initial="loose",held=True)
task("remove_bridge","bridge","place:beam:home_beam",
     "只拆下横梁放回长框，桥墩不要动。|把顶部长条取下放进长方框，保留两座桥墩。",
     "Remove only the beam and return it to the long outline.|Put the crossbar back on its rectangle without shifting either pillar.",initial="built")
task("align_key","socket","place:tab:slit",
     "旋转青色长键使它落入细槽。|将青色键转到槽的方向，放到底。",
     "Rotate the teal key to seat it in the narrow slot.|Fit the turquoise bar into the matching slanted recess.")
task("insert_spacer","socket","place:washer:post",
     "把铜环套在定位柱上。|将黄铜垫圈套过圆柱，放到底。",
     "Slip the brass washer over the post.|Fit the ring around the pin all the way down.")
task("pull_key","socket","place:tab:home_tab",
     "把青色键从槽中拔出，水平归位到同色标记。|取出长键，按青色框方向放回。",
     "Extract the teal key and align it with its home mark.|Lift the key out of its slot and lay it straight on the teal outline.",initial="full")
task("remove_spacer","socket","place:washer:home_washer",
     "取下铜环，放回金色圆标。|从柱上取出垫圈归位。",
     "Lift the ring off the pin and return it to the gold mark.|Remove the brass washer from the post and put it back in the circle.",initial="full")
task("populate_socket","socket","place:washer:post place:tab:slit",
     "先把垫圈套上柱，再将长键旋入斜槽。|依次装上铜环与青色键。",
     "Install the washer on the post before fitting the key in the slot.|Seat the ring first, then align and insert the teal bar.")
task("strip_socket","socket","place:tab:home_tab place:washer:home_washer",
     "依次拆下长键和铜环，放回各自的标记。|先将青色键归位，再取下垫圈放回圆标。",
     "Take out the key, then the washer. Return both to their marks.|Unseat the teal bar before removing the ring and park each in its outline.",initial="full",held=True)

task("push_straight","route","push:puck:finish",
     "让圆片沿桌面直推到绿圈，全程不能提起。|沿台面把滑片推到绿色终点，不能抓起。",
     "Push the puck along the surface to the green circle without lifting.|Slide the disk to the green finish. Keep it on the table.")
task("pass_gate","route","push:puck:gate push:puck:finish",
     "沿桌面把圆片推过黄门，再推到绿圈。|不抬起滑片，先过黄色窄门再到绿标。",
     "Push the disk through the yellow gate, then into the green ring.|Keep the puck down and slide it through the yellow opening to green.",initial="gate")
task("dogleg","route","push:puck:elbow push:puck:finish",
     "在台面上把圆片推至橙色拐点，再转直角推到绿圈。|沿桌面先到橙标，再沿垂直方向推到绿色终点。",
     "Slide the puck to orange, turn the corner and push it to green.|Push along the table in an L shape through orange, ending at green.",initial="corner")
task("detour","route","push:puck:elbow push:puck:gate push:puck:finish",
     "不能抓起圆片。推到橙标，绕过挡块，经黄标到达绿圈。|沿台面依次推过橙、黄、绿三个标记，避开挡块。",
     "Keep the puck down. Route it around the stop via orange and yellow to green.|Push around the barrier through orange, yellow and finally green, in order.",initial="detour",held=True)
task("return_puck","route","push:puck:finish push:puck:start",
     "把圆片推到绿圈后，沿桌面推回白色起点。|不许抓取，推至绿色标记，再退回白圈。",
     "Push the puck to green then slide it back to the white start.|Without lifting, take the disk to green and push it back to white.",held=True)

task("open_drawer","drawer","slide:drawer:open",
     "抓住拉手，拉开小抽屉。|把抽屉完全拉出。",
     "Grasp the handle and open the drawer.|Pull the parts drawer all the way out.")
task("close_drawer","drawer","slide:drawer:shut",
     "抓住拉手把抽屉关好。|用拉手将小抽屉完全送回。",
     "Slide the drawer closed by its handle.|Use the handle to shut the drawer completely.",initial="open")
task("store_fuse","drawer","place:fuse:inside",
     "把橙色保险块放进已打开的抽屉。|将橙色零件收进敞开的抽屉内。",
     "Put the orange fuse into the open drawer.|Stow the orange component in the open drawer.",initial="open")
task("retrieve_fuse","drawer","place:fuse:home_fuse",
     "取出抽屉里的保险块，放回橙色框内。|从打开的抽屉中取出橙色零件，置于橙标。",
     "Take the fuse out of the open drawer and put it in the orange outline.|Return the orange part from the drawer to its mark.",initial="loaded")
task("stow_and_shut","drawer","slide:drawer:open place:fuse:inside slide:drawer:shut",
     "拉开抽屉，放入保险块，再把抽屉关好。|先开抽屉，把橙色件收进去，最后推回抽屉。",
     "Open the drawer, store the fuse inside and close it.|Pull the drawer open, put the orange part inside, then shut the drawer.",held=True)
task("fetch_and_shut","drawer","slide:drawer:open place:fuse:home_fuse slide:drawer:shut",
     "打开抽屉取出保险块，放到橙标，再关好抽屉。|拉开抽屉，将里面的橙色件归位，最后关上抽屉。",
     "Open the drawer, return the fuse to its orange mark and close the drawer.|Retrieve the fuse, place it in its outline and slide the drawer shut.",initial="stored",held=True)

task("set_gain","console","spin:dial:high",
     "将旋钮的白色指针转到绿色刻线。|调高增益，指针对准绿标。",
     "Turn the knob until the white pointer lines up with green.|Set gain high at the green tick.")
task("set_low","console","spin:dial:low",
     "把白色指针转到橙色刻线。|调低增益到橙标。",
     "Turn the white pointer to the orange tick.|Reduce gain by setting the dial to orange.")
task("zero_dial","console","spin:dial:zero",
     "把增益旋钮归到中间白线。|转动旋钮，使白色指针回零。",
     "Center the gain knob on the white zero mark.|Return the dial to its middle white tick.",initial="high")
task("dial_sweep","console","spin:dial:low spin:dial:high spin:dial:zero",
     "校验旋钮，依次停在橙、绿、白三条刻线上，每次都要放手。|低位松手，高位松手，最后回零并松手。",
     "Calibrate the dial. Release at orange, then green, then white.|Sweep low, high, zero, letting go at every stop.",held=True)
task("press_start","console","press:start:tap",
     "按下绿色启动键并松开。|轻按一次绿色按钮。",
     "Press and release the green start button.|Tap the green switch once.")
task("press_stop","console","press:stop:tap",
     "按下红色停止键并松开。|单击一次红色按钮。",
     "Press and release the red stop button.|Tap the red switch once.")
task("double_tap","console","press:start:tap press:start:tap",
     "按两次绿色键，中间让按钮完全弹起。|绿色按钮要完整按下并释放两次。",
     "Double tap the green button with a full release between presses.|Press green twice. Let it spring back each time.")
task("long_press","console","press:stop:hold",
     "红色按钮按住至少半秒后松开。|长按红色停止键满半秒，再放开。",
     "Hold red for at least half a second, then release.|Keep the stop switch down for half a second or more before letting go.")
task("test_cycle","console","press:start:tap press:stop:tap",
     "依次点按启动、停止。|先点绿键，后点红键。",
     "Tap start and then stop.|Press green followed by red.")
task("arm_and_start","console","slide:lock:armed press:start:tap",
     "将蓝色滑块切到绿色端，再按绿色启动键。|先把锁移到绿端，再点按启动。",
     "Move the blue lock to the green end, then press start.|Arm the slider at green before tapping the green key.")
task("arm_slider","console","slide:lock:armed",
     "把蓝色滑块移到绿色端。|抓住蓝色滑块，沿轨道拉到绿标。",
     "Slide the blue lock to the green end.|Move the blue carriage along its rail to green.")
task("safe_slider","console","slide:lock:safe",
     "把蓝色滑块退回红色端。|沿导轨将蓝色滑块复位到红标。",
     "Return the blue slider to the red end.|Set the carriage back to the red mark.",initial="armed")
task("startup","console","slide:lock:armed spin:dial:high press:start:tap",
     "按顺序将滑块移至绿端，旋钮对准绿线，按下绿色启动键。|解锁到绿端，调高增益，然后点按启动。",
     "Move the lock to green, set the dial to green and tap start, in that order.|Arm the slider, turn gain high, then press green.",held=True)
task("shutdown","console","press:stop:hold spin:dial:zero slide:lock:safe",
     "按住红键半秒，旋钮回到白线，再把滑块退至红端。|先长按停止至少半秒，增益归零，最后锁回红端。",
     "Hold stop for half a second, zero the dial, then slide the lock to red.|Long press red, center the knob at white and finally return the slider to red.",initial="running",held=True)
task("commission","console","slide:lock:armed spin:dial:high press:start:tap press:stop:hold spin:dial:zero slide:lock:safe",
     "把滑块推到绿端，旋钮调至绿线，按绿键启动。再长按红键半秒，旋钮回白线，滑块回红端。|先解锁、调高、启动，再长按停止半秒、回零、上锁。滑块绿端解锁，红端上锁。",
     "Move the lock and then dial to green. Tap start, hold red for half a second, zero the dial and return the lock to red.|Arm, turn high and start. Then hold stop for half a second, center the dial and lock at red.",held=True)

from .orders import extend
extend(task)
TASKS=MappingProxyType(_TASKS)
SCENES=tuple(dict.fromkeys(t.scene for t in TASKS.values()))
SPLITS=('train','dev','debug','challenge_debug','iid','layout','appearance','mechanics','language','composition','combined','objects')
GROUPS={'challenge_debug':1002,'debug':1001,'train':1103,'dev':2027,'test':4701}
def suite(split="train"):
    if split not in SPLITS:raise ValueError(split)
    if split in ('debug','challenge_debug'):return tuple(TASKS)
    if split=='objects':
        from .parts import PROFILES
        return tuple(n for n,t in TASKS.items() if t.scene in PROFILES and not t.held)
    return tuple(k for k,t in TASKS.items() if t.held==(split=='composition'))
def seed_code(scene,initial,split,index,stream="base"):
    """Same exogenous state for different instructions and paired interventions."""
    if split not in SPLITS or not isinstance(index,(int,np.integer)) or not 0<=index<2**31:raise ValueError((split,index))
    group=GROUPS.get(split,GROUPS["test"])
    tag=f"pb2a/{scene}/{initial}/{group}/{int(index)}/{stream}".encode('ascii')
    return int.from_bytes(hashlib.sha256(tag).digest()[:8],'little')
def streams(t,split,index,stream="base"):
    return np.random.default_rng(seed_code(t.scene,t.initial,split,index,stream))
