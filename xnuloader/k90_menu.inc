/* Included by loader_06a_screen_ui.inc after the original SPMI edge filter.
 * Rendering and dispatch are separate. Return the upstream MENU_CHOICE_*;
 * neither the renderer nor this event loop sets a slot or writes storage. */
#define K90_TIMER_MS 5000
#define K90_DEFAULT MENU_CHOICE_ANDROID
/* Phone builds require explicit confirmation by default. The host tests
 * use the requested five-second auto mode without linking a slot writer. */
#ifndef K90_REQUIRE_POWER
# ifdef DIRECT_PHONE_PLAT
#  define K90_REQUIRE_POWER 1
# else
#  define K90_REQUIRE_POWER 0
# endif
#endif
static int k90_slots_known(void)
{
    return (android_slot=='a' && loader_slot=='b') || (android_slot=='b' && loader_slot=='a');
}
static int k90_pick(int current,int step)
{
    static const int order[3]={MENU_CHOICE_ANDROID,MENU_CHOICE_IOS,MENU_CHOICE_FASTBOOT};
    int pos=current==MENU_CHOICE_ANDROID ? 0 : current==MENU_CHOICE_IOS ? 1 : 2;
    return order[(pos+3+step)%3];
}
#define MY_BG 0xf5f4fbu
#define MY_TX 0x201d32u
#define MY_DIM 0x565368u
#define MY_FG 0x57449au
static void my_label(const struct k90_mask *m,int x,int y,uint32_t color){
    k90_mark(m,x+m->w/2,y,color,256);
}
static void k90_flower(int ms){
    int phase=(ms%24000)*1024/24000;
    int r=85+4*k90_sin((ms%3200)*1024/3200)/4096;
    k90_clear(318,MY_BG);
    for(int i=0;i<10;i++){
        int a=i*1024/10+phase;
        k90_bead(160+r*k90_cos(a)/4096,159+r*k90_sin(a)/4096,45,0xc7b4ff,256);
    }
    k90_bead(160,159,92,0xc7b4ff,256);
    k90_bead(160,159,52,MY_FG,256);
    k90_mark(&k_power,160,159,0xffffff,256);
    k90_copy(0,0,316,318,758,224);
}
static void k90_heading(void){
    ui_fill(0,0,1156,2510,MY_BG);
    k90_clear(452,MY_BG);
    my_label(&k_top,26,151,MY_TX);
    my_label(&k_bottom,24,302,MY_FG);
    k90_copy(0,0,1000,452,78,154);
}
/* Keep the stock menu's actual disk match and kernel version. The static
 * art is not evidence of which system is installed on this phone. */
static void k90_version_note(const char *text, int y)
{
    int scale = 2, limit = 80;
    int width = ui_measure_text_ex(text, limit, scale, 0);
    if (width > (int)SCREEN.width - 96) {
        scale = 1;
        width = ui_measure_text_ex(text, limit, scale, 0);
    }
    while (width > (int)SCREEN.width - 96 && limit > 1) {
        width = ui_measure_text_ex(text, --limit, scale, 0);
    }
    ui_draw_text_ex(((int)SCREEN.width - width) / 2, y, text, scale, limit, MY_DIM, MY_BG, 0, 0);
}

static void k90_footer(void){
    k90_clear(160,MY_BG);
    k90_mark(&k_updown,170,80,MY_FG,256);
    k90_mark(&k_vol,333,80,MY_DIM,256);
    k90_mark(&k_power,595,80,MY_FG,256);
    k90_mark(&k_pwr,756,80,MY_DIM,256);
    k90_copy(0,0,1000,160,78,2110);
    k90_version_note(menu_ios_title, 2290);
    k90_version_note(menu_kernel_text, 2334);
    k90_version_note(loader_version(), 2378);
}
static void k90_card(int item,int focus){
    int ios=item==MENU_CHOICE_IOS, diag=item==MENU_CHOICE_FASTBOOT;
    int h=diag?172:342, mid=h/2, y=diag?1390:ios?1000:638;
    int f=focus,pad=(256-f)*22/256, x=80+18*f/256;
    int bend=f*(256-f)/1366;
    uint32_t face=ui_blend(diag?MY_BG:0xe9e7f1,diag?0xffdec5:ios?0xb3ebd9:0xd9ccff,f);
    uint32_t accent=diag?0x863b10:ios?0x006653:MY_FG;
    k90_clear(h,MY_BG);
    if(diag){
        k90_box(22,8,956,156,78,3,face,ui_blend(0xc7c2d4,accent,f),face);
        k90_mark(&k_diag,104,mid,MY_DIM,256);
        my_label(&k_recovery,165,mid,MY_TX);
        my_label(&k_diagnostics,380,mid,MY_DIM);
    }else{
        int r=55+61*f/256+bend;
        k90_box(pad,pad,1000-2*pad,h-2*pad,r,0,face,0,face);
        if(ios){
            my_label(&k_smallfruit,x,mid-38,0x080808);
            my_label(&k_ios,x+94,mid-32,0x080808);
        }else{
            my_label(&k_miword,x,mid-31,0x070707);
            my_label(&k_osblue,x,mid-31,0x2055ff);
        }
        char slot=ios?loader_slot:android_slot;
        const struct k90_mask *label=slot=='a'?&k_slot0:slot=='b'?&k_slot1:ios?&k_ram:&k_current;
        my_label(ios?&k_iossub:&k_androidsub,x,mid+70,MY_DIM);
        k90_bead(x+185,mid+71,4,MY_DIM,256);
        my_label(label,x+215,mid+70,MY_DIM);
    }
    int cx=882-pad/2;
    k90_bead(cx,mid,41+bend/2,ui_blend(0xc9c5d6,accent,f),256);
    k90_bead(cx,mid,36+bend/2,face,256-f);
    k90_mark(&k_tick,cx,mid+2,0xffffff,f);
    k90_copy(0,0,1000,h,78,y);
}
static void k90_dial(int ms,int elapsed,int warm,int manual,int target){
    static const struct k90_mask *const digits[5]={&k_n1,&k_n2,&k_n3,&k_n4,&k_n5};
    k90_flower(ms);
    uint32_t c=ui_blend(MY_FG,0x006653,warm);
    int left=K90_TIMER_MS-k90_limit(elapsed,K90_TIMER_MS);
    k90_clear(292,MY_BG);
    if(manual){
        k90_mark(&k_power,76,103,c,256);
        my_label(k90_slots_known()?&k_hold:&k_unknown,135,103,MY_TX);
    }else{
        int i=k90_limit((left-1)/1000,4);
        int q=elapsed<1000?256:k90_curve(elapsed%1000,0,210);
        int dy=40*(256-q)/256;
        if(i<4)k90_mark(digits[i+1],68,101+dy-40,c,k90_limit(256-2*q,256));
        k90_mark(digits[i],68,101+dy,c,k90_limit(2*q,256));
        my_label(&k_sec,120,104,MY_DIM);
        k90_mark(target==MENU_CHOICE_IOS?&k_iosright:&k_hyper,target==MENU_CHOICE_IOS?964-k_iosright.w/2:964-k_hyper.w/2,104,c,256);
    }
    int end=48+902*left/K90_TIMER_MS;
    if(manual)end=48;
    if(end<916)k90_box(end+22,207,954-end-22,20,10,0,0xdcd8e8,0,0xdcd8e8);
    k90_bead(954,217,8,manual?MY_DIM:c,256);
    if(!manual){
        for(int x=48;x<=end;x+=2){
            int a=k90_limit((x-48)*4,256)*k90_limit((end-x)*4,256)/256;
            int dy=k90_sin(x*5-ms/2)*a/65536;
            k90_bead(x,217+dy,12,c,256);
        }
    }
    k90_copy(0,0,1000,292,78,1670);
}

static int k90_time(uint64_t now,uint64_t start,uint64_t freq)
{
    uint64_t delta=now-start;
    if(delta>freq*86400)return 86400000;
    return (int)(delta*1000/freq);
}
enum k90_input { K90_NONE, K90_UP, K90_DOWN, K90_ACCEPT, K90_RECOVERY };
static int k90_input(efi_simple_text_input *cin,struct spmi_btn_ctx *buttons,
                     uint64_t now,uint64_t *read_at,uint64_t period)
{
    int queued=K90_NONE;
    if(cin && cin->read_key_stroke){
        efi_input_key k;
        if(!EFI_ERROR(cin->read_key_stroke(cin,&k))){
            char16 v=k.unicode_char;
            if(k.scan_code==1 || v=='+' || v=='k' || v=='1')queued=K90_UP;
            else if(k.scan_code==2 || v=='-' || v=='j' || v=='2')queued=K90_DOWN;
            else if(v=='3' || k.scan_code==0x0017)queued=K90_RECOVERY;
            else if(k.scan_code==3 || v=='\r' || v=='\n' || v==' ')queued=K90_ACCEPT;
            /* Ignore repeated firmware notifications from an already-held key.
             * SPMI tracks release and a second, independently debounced press. */
            struct spmi_btn *b=queued==K90_UP?&buttons->vol_up:
                queued==K90_DOWN?&buttons->vol_down:queued==K90_ACCEPT?&buttons->pwr:NULL;
            if(b && b->usable && (!b->live || b->last || b->down))queued=K90_NONE;
        }
    }
    if(now-*read_at<period)return queued;
    *read_at=now;
    int pwr=0,up=0,down=0;
    uint8_t b=0;
    if((buttons->pwr.usable || buttons->vol_down.usable) && spmi_obsrv_read(buttons->pon_ch,0x10,&b,1)){
        pwr=spmi_btn_edge(&buttons->pwr,(b&0x80u)!=0);
        down=spmi_btn_edge(&buttons->vol_down,(b&0x40u)!=0);
    }
    if(buttons->vol_up.usable && spmi_obsrv_read(buttons->pin_ch,0x10,&b,1))
        up=spmi_btn_edge(&buttons->vol_up,(b&1u)==0);
    return up?K90_UP:down?K90_DOWN:pwr?K90_ACCEPT:queued;
}
static void k90_pump(void)
{
    for(int i=0;i<32 && boot_menu_active;i++)usb_poll_command();
}
static int k90_menu(void)
{
    efi_simple_text_input *cin=(efi_simple_text_input *)ST->con_in;
    struct spmi_btn_ctx buttons;
    if(!loader_slot && !android_slot)slot_detect();
    spmi_buttons_init(&buttons);
    int choice=K90_DEFAULT, warm=choice==MENU_CHOICE_IOS?256:0, warm0=warm;
    int focus[3]={0,0,0},old[3]={0,0,0};
    focus[choice]=256;
    UI.ready=1; UI.pct=-1; UI.spin_at=ui_now(); UI.usb_chrome_drawn=0;
    usb_menu_interrupted=0; boot_menu_active=1; k90_watch=0;
    k90_heading();
    for(int i=0; i<3 && boot_menu_active; i++){k90_card(i,focus[i]);k90_pump();}
    if(!boot_menu_active)return MENU_CHOICE_FASTBOOT;
    k90_footer();
    int can_select=(cin && cin->read_key_stroke) ||
        (buttons.pwr.usable && (buttons.vol_down.usable || buttons.vol_up.usable));
    int gated=K90_REQUIRE_POWER || !k90_slots_known() || !can_select;
    int manual=gated;
    k90_dial(0,0,warm,manual,choice);
    uint64_t freq=ui_freq(),period=freq/100+1;
    uint64_t start=ui_now(),deadline_base=start,read_at=start,changed=start,last=start;
    int moving=0,previous=K90_NONE;
    uint64_t pet=start,key_at=start;
    while(boot_menu_active){
        k90_pump();
        if(!boot_menu_active)break;
        uint64_t now=ui_now();
        uint64_t expires=deadline_base+freq*K90_TIMER_MS/1000;
        int final_read=!manual && now>=expires && read_at<expires;
        int event=k90_input(cin,&buttons,now,&read_at,final_read?0:period);
        if(now-pet>=freq*5){ wdt_pet(); pet=now; }
        /* Merge a firmware key and its delayed PMIC edge for the same press. */
        if(event!=K90_NONE){
            if(event==previous && now-key_at<freq/8)event=K90_NONE;
            else { previous=event; key_at=now; }
        }
        if(event==K90_ACCEPT)break;
        if(event!=K90_NONE){
            int target=event==K90_RECOVERY?MENU_CHOICE_FASTBOOT:k90_pick(choice,event==K90_UP?-1:1);
            if(choice!=target){
                for(int i=0;i<3;i++)old[i]=focus[i];
                choice=target; warm0=warm; moving=1;
                changed=deadline_base=now;
                manual=choice==MENU_CHOICE_FASTBOOT || gated;
            }
        }
        int elapsed=k90_time(now,deadline_base,freq);
        if(!manual && elapsed>=K90_TIMER_MS){
            int pending=(buttons.vol_down.usable && buttons.vol_down.live && buttons.vol_down.last && !buttons.vol_down.down) ||
                        (buttons.vol_up.usable && buttons.vol_up.live && buttons.vol_up.last && !buttons.vol_up.down);
            if(pending && elapsed<K90_TIMER_MS+45)continue;
            break;
        }
        if(now-last<freq/K90_FPS)continue;
        last=now;
        if(moving){
            int q=k90_curve(k90_time(now,changed,freq),0,340);
            warm=k90_mix(warm0,choice==MENU_CHOICE_IOS?256:0,q);
            for(int i=0;i<3 && boot_menu_active;i++){
                int v=k90_mix(old[i],i==choice?256:0,q);
                if(v!=focus[i]){focus[i]=v; k90_card(i,v);k90_pump();}
            }
            moving=q<256;
        }
        if(boot_menu_active)k90_dial(k90_time(now,start,freq),elapsed,warm,manual,choice);
    }
    if(!boot_menu_active)return MENU_CHOICE_FASTBOOT;
    k90_pump();
    if(!boot_menu_active)return MENU_CHOICE_FASTBOOT;
    ui_fill(0,0,1156,2510,UI_BLACK);
    if(choice==MENU_CHOICE_IOS){
        /* Lock the selection now. Power again skips the optional intro;
         * USB takeover always wins, even mid-transition. */
        uint64_t begin=ui_now();
        int frame=-1;
        while(boot_menu_active){
            k90_pump();
            if(!boot_menu_active)break;
            uint64_t now=ui_now();
            int t=k90_time(now,begin,freq);
            if(t>=K90_INTRO_MS)break;
            if(k90_input(cin,&buttons,now,&read_at,period)==K90_ACCEPT){
                if(previous!=K90_ACCEPT || now-key_at>=freq/8)break;
                key_at=now;
            }
            int next=t*K90_FPS/1000;
            if(next!=frame){frame=next;k90_intro(t);}
        }
        if(!boot_menu_active)return MENU_CHOICE_FASTBOOT;
        k90_intro(K90_INTRO_MS);
        k90_pump();
        if(!boot_menu_active)return MENU_CHOICE_FASTBOOT;
        k90_watch=1;
        ui_draw_ios_boot_splash();
    }
    boot_menu_active=0;
    return choice;
}
