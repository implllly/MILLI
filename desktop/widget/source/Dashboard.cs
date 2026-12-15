using System;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Markup;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Input;
using System.Windows.Threading;
using System.Diagnostics;
using System.Threading;
using System.Web.Script.Serialization;
using System.Reflection;

public class Status {
    public string iteration {get;set;} public int done {get;set;}
    public string current {get;set;}
    public string updated {get;set;}
    public string note {get;set;}
    public string[] steps {get;set;}
}
public class Dashboard {
    static string root=AppDomain.CurrentDomain.BaseDirectory;
    static string file=Path.Combine(root,"status.json");
    static string position=Path.Combine(root,"position.txt");
    static DateTime changed=DateTime.MinValue;
    static Window w;
    static bool opened,mini;
    static T Get<T>(string key) where T:class {return (T)w.FindName(key);}
    static Button B(string k){return Get<Button>(k);}
    static TextBlock T(string k){return Get<TextBlock>(k);}
    static Brush Ink(string color){return (Brush)new BrushConverter().ConvertFromString(color);}
    static void Bounds() {
        w.UpdateLayout();
        Rect r=SystemParameters.WorkArea;
        w.Left=Math.Max(r.Left,Math.Min(r.Right-w.ActualWidth,w.Left));
        w.Top=Math.Max(r.Top,Math.Min(r.Bottom-w.ActualHeight,w.Top));
    }
    static void Drag(object sender, MouseButtonEventArgs e) {
        if(e.ChangedButton!=MouseButton.Left || e.LeftButton!=MouseButtonState.Pressed) return;
        try {w.DragMove();File.WriteAllText(position,(int)w.Left+","+(int)w.Top);}catch(Exception){}
    }
    static void Fold(){
        Get<StackPanel>("Body").Visibility=mini?Visibility.Collapsed:Visibility.Visible;
        T("Mini").Visibility=mini?Visibility.Visible:Visibility.Collapsed;
        T("Sub").Visibility=mini?Visibility.Collapsed:Visibility.Visible;
        Get<StackPanel>("Panel").Visibility=opened?Visibility.Visible:Visibility.Collapsed;
        B("Fold").ToolTip=mini?"显示进度条":"收成一行";
        Get<System.Windows.Shapes.Path>("FoldIcon").LayoutTransform=new RotateTransform(mini?180:0);
        Get<System.Windows.Shapes.Path>("Chevron").LayoutTransform=new RotateTransform(opened?180:0);
        Bounds();
    }
    static void Update(){
        try{
            var d=File.GetLastWriteTimeUtc(file);
            if(d==changed)return;
            var s=new JavaScriptSerializer().Deserialize<Status>(File.ReadAllText(file));
            int n=s.steps.Length;
            if(n==0 || s.done<0 || s.done>n || String.IsNullOrWhiteSpace(s.current))return;
            double f=s.done/(double)n;
            string percent=Math.Floor(100*f+0.5)+"%";
            T("Mini").Text=percent+"   ·   "+s.done+"/"+n;
            string phase=String.IsNullOrWhiteSpace(s.iteration)?"工程交付":s.iteration; T("Sub").Text=phase; T("Sub").ToolTip=phase;w.Title="MILLI v1.0 · "+phase; T("Last").Text=s.done>0?"✓  "+s.steps[s.done-1]:"准备就绪";T("Last").ToolTip=T("Last").Text; T("Current").Text=s.current;T("Current").ToolTip=s.current;
            T("Percent").Text=percent;
            T("Count").Text="已完成 "+s.done+" / "+n+" 项";
            T("Stamp").Text=s.updated.Substring(11,8)+" 更新";
            T("Stamp").ToolTip=s.updated;
            T("Note").Text=s.note;
            Get<Border>("Fill").Width=276*f;
            var panel=Get<StackPanel>("Items");panel.Children.Clear();
            for(int i=0;i<n;i++) {
                var row=new StackPanel{Orientation=Orientation.Horizontal,Height=22};
                var color=Ink(i<s.done?"#006A5E":i==s.done?"#0F3937":"#627674");
                row.Children.Add(new TextBlock{Text=i<s.done?"✓":i==s.done?"›":"○",Width=21,Foreground=color,FontWeight=FontWeights.Bold,FontFamily=new FontFamily("Segoe UI Symbol"),FontSize=13,VerticalAlignment=VerticalAlignment.Center});
                row.Children.Add(new TextBlock{Text=s.steps[i],FontSize=12.0,Foreground=color,FontFamily=new FontFamily("Microsoft YaHei UI"),VerticalAlignment=VerticalAlignment.Center,FontWeight=i==s.done?FontWeights.Bold:FontWeights.Normal});
                panel.Children.Add(row);
            }
            changed=d;if(w.IsLoaded)Bounds();
        }catch(Exception){} // Retry a partial read while the status file is being written.
    }
    static void Shot(string name){
        w.UpdateLayout();
        var content=(FrameworkElement)w.Content;
        content.Measure(new Size(Double.PositiveInfinity,Double.PositiveInfinity));
        var size=content.DesiredSize;
        content.Arrange(new Rect(size));
        var bmp=new RenderTargetBitmap((int)Math.Ceiling(size.Width*2),(int)Math.Ceiling(size.Height*2),192,192,PixelFormats.Pbgra32);
        bmp.Render(content);
        var enc=new PngBitmapEncoder();
        enc.Frames.Add(BitmapFrame.Create(bmp));
        using(var f=File.Create(Path.Combine(root,name+".png")))enc.Save(f);
    }
    [STAThread] public static void Main(string[] args){
        bool preview=args.Length==1 && args[0]=="--preview";
        using(var single=new Mutex(false,"Local\\MILLI_Grus_Progress_1215_v1")){
            if(!preview && !single.WaitOne(0)) return;
            try{
                var app=new Application();
                using(var stream=Assembly.GetExecutingAssembly().GetManifestResourceStream("Widget.xaml"))w=(Window)XamlReader.Load(stream);
                if(preview){w.Opacity=0;w.Topmost=false;}
                B("Dismiss").Click+=delegate{w.Close();};
                B("More").Click+=delegate{opened=!opened;Fold();};
                B("Fold").Click+=delegate{mini=!mini;Fold();};
                var output=Directory.GetParent(root.TrimEnd(Path.DirectorySeparatorChar)).FullName;
                B("Overview").Click+=delegate{
                    try{
                        string overview=Path.Combine(output,"MILLI-v1.0-Start.html");
                        if(!File.Exists(overview))overview="https://github.com/milli-project/MILLI";
                        Process.Start(new ProcessStartInfo(overview){UseShellExecute=true});
                    }catch(Exception){
                        T("Note").Text="浏览器未能打开总览，请访问 https://github.com/milli-project/MILLI 。";
                        Bounds();
                    }
                };
                B("Folder").Click+=delegate{
                    try{Process.Start(new ProcessStartInfo(output){UseShellExecute=true});}
                    catch(Exception){T("Note").Text="请在资源管理器中打开 "+output;Bounds();}
                };
                Get<StackPanel>("Grip").MouseLeftButtonDown+=Drag;
                Get<Grid>("DragDetail").MouseLeftButtonDown+=Drag;
                w.PreviewKeyDown+=delegate(object sender,KeyEventArgs e){if(e.Key==Key.Escape){opened=false;mini=true;Fold();}};
                Update();
                Rect r=SystemParameters.WorkArea;
                w.Left=r.Right-342; w.Top=r.Top+64;
                try{var p=File.ReadAllText(position).Split(',');w.Left=int.Parse(p[0]);w.Top=int.Parse(p[1]);}catch(Exception){}
                var t=new DispatcherTimer{Interval=TimeSpan.FromSeconds(1)};
                var fs=new FileSystemWatcher(root,"status.json");
                fs.NotifyFilter=NotifyFilters.FileName|NotifyFilters.Size|NotifyFilters.LastWrite;
                FileSystemEventHandler update=(o,a)=>{if(!w.Dispatcher.HasShutdownStarted)w.Dispatcher.BeginInvoke((Action)Update);};
                fs.Created+=update;fs.Changed+=update;fs.Renamed+=(o,a)=>update(o,a);
                t.Tick+=delegate{Update();};
                w.Loaded+=delegate{Bounds();if(!preview){t.Start();fs.EnableRaisingEvents=true;}};
                w.Closed+=delegate{t.Stop();fs.Dispose();};
                if(preview)w.ContentRendered+=delegate{
                    Shot("collapsed");opened=true;Fold();
                    w.Dispatcher.BeginInvoke(DispatcherPriority.ApplicationIdle,(Action)delegate{
                        Shot("expanded");mini=true;Fold();
                        w.Dispatcher.BeginInvoke(DispatcherPriority.ApplicationIdle,(Action)delegate{
                            Shot("mini");w.Close();
                        });
                    });
                };
                app.Run(w);
            }catch(Exception ex){File.WriteAllText(Path.Combine(root,"widget-error.txt"),ex.ToString());Environment.ExitCode=1;}
            finally{if(!preview)single.ReleaseMutex();}
        }
    }
}
