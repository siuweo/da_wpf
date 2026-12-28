using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Text;

namespace DUC_GUI.Models
{
    public enum ProgramBlockType { Move, Line, Delay, Gpio, IfBranch, ElseBranch, EndIf }

    /// <summary>Lớp cơ sở cho tất cả các khối lệnh trong chương trình robot.
    /// Khung "SỬA KHỐI ĐANG CHỌN" (MainWindow) sửa trên 1 BẢN SAO (Clone); bấm ÁP DỤNG thì bản sao thay
    /// khối cũ trong chương trình, HUỶ thì bỏ. Mỗi trường đổi báo PropertyChanged cho chính nó và DisplaySummary.</summary>
    public abstract class ProgramBlock : INotifyPropertyChanged
    {
        public abstract ProgramBlockType BlockType { get; }
        public abstract string DisplaySummary { get; }

        public event PropertyChangedEventHandler? PropertyChanged;
        protected void OnPropertyChanged(string name) =>
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(name));

        /// <summary>Bản sao để sửa (các trường đều là string/int/bool), không mang người nghe PropertyChanged
        /// của bản gốc.</summary>
        public ProgramBlock Clone()
        {
            var copy = (ProgramBlock)MemberwiseClone();
            copy.PropertyChanged = null;
            return copy;
        }
    }

    // ===================================================================================
    // MOVE BLOCK: Di chuyển robot đến tọa độ cụ thể (mm, độ – Z THỰC TẾ, không cộng offset)
    // ===================================================================================
    public class MoveBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.Move;
        private string _x = "0";
        public string X { get => _x; set { _x = value; OnPropertyChanged(nameof(X)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _y = "0";
        public string Y { get => _y; set { _y = value; OnPropertyChanged(nameof(Y)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _z = "0";
        public string Z { get => _z; set { _z = value; OnPropertyChanged(nameof(Z)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _theta = "0";
        public string Theta { get => _theta; set { _theta = value; OnPropertyChanged(nameof(Theta)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _time = "1000";
        public string Time { get => _time; set { _time = value; OnPropertyChanged(nameof(Time)); OnPropertyChanged(nameof(DisplaySummary)); } }
        public override string DisplaySummary =>
            $"X={X}  Y={Y}  Z={Z}  Θ={Theta}  T={Time}ms";
    }

    // ===================================================================================
    // LINE BLOCK: Đi THẲNG tới toạ độ (từ đích của khối trước) với tốc độ Speed mm/s.
    //   IPC tự chia đoạn thẳng thành chuỗi điểm và phát cho driver mỗi 1 ms -> luôn chạy ở CSP.
    // ===================================================================================
    public class LineBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.Line;
        private string _x = "0";
        public string X { get => _x; set { _x = value; OnPropertyChanged(nameof(X)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _y = "0";
        public string Y { get => _y; set { _y = value; OnPropertyChanged(nameof(Y)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _z = "0";
        public string Z { get => _z; set { _z = value; OnPropertyChanged(nameof(Z)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _theta = "0";
        public string Theta { get => _theta; set { _theta = value; OnPropertyChanged(nameof(Theta)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private string _speed = "50";
        public string Speed { get => _speed; set { _speed = value; OnPropertyChanged(nameof(Speed)); OnPropertyChanged(nameof(DisplaySummary)); } }   // mm/s
        private string _acc = "500";
        public string Acc { get => _acc; set { _acc = value; OnPropertyChanged(nameof(Acc)); OnPropertyChanged(nameof(DisplaySummary)); } }   // mm/s^2
        public override string DisplaySummary =>
            $"X={X}  Y={Y}  Z={Z}  Θ={Theta}  v={Speed}mm/s  a={Acc}mm/s²";
    }

    // ===================================================================================
    // DELAY BLOCK: Dừng chương trình trong N ms
    // ===================================================================================
    public class DelayBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.Delay;
        private string _delayMs = "500";
        public string DelayMs { get => _delayMs; set { _delayMs = value; OnPropertyChanged(nameof(DelayMs)); OnPropertyChanged(nameof(DisplaySummary)); } }
        public override string DisplaySummary => $"{DelayMs} ms";
    }

    // ===================================================================================
    // GPIO BLOCK: Bật/tắt 1 chân GPIO của PLC (qua USB-Serial trên IPC)
    // ===================================================================================
    public class GpioBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.Gpio;
        private int _pin = 2;
        public int Pin { get => _pin; set { _pin = value; OnPropertyChanged(nameof(Pin)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private int _value = 0;
        public int Value { get => _value; set { _value = value; OnPropertyChanged(nameof(Value)); OnPropertyChanged(nameof(DisplaySummary)); } }   // 0 / 1
        public override string DisplaySummary => $"PIN={Pin}  →  {Value}";
    }

    // ===================================================================================
    // IF BRANCH BLOCK: IF/ELSEIF theo camera_detect_id.
    //   Mỗi nhánh tự động bắt đầu bằng 1 lệnh PICK: robot đuổi theo vật trên băng tải và gắp,
    //   sau đó chạy các khối Move/Delay/GPIO nằm sau dòng này (tới ELSEIF/ELSE/END) = "body".
    // ===================================================================================
    public class IfBranchBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.IfBranch;

        private int _conditionId = 1;
        public int ConditionId { get => _conditionId; set { _conditionId = value; OnPropertyChanged(nameof(ConditionId)); OnPropertyChanged(nameof(DisplaySummary)); } }
        private bool _isFirstIf = true;
        public bool IsFirstIf { get => _isFirstIf; set { _isFirstIf = value; OnPropertyChanged(nameof(IsFirstIf)); OnPropertyChanged(nameof(DisplaySummary)); } }   // true=IF, false=ELSEIF

        public override string DisplaySummary
        {
            get
            {
                string keyword = IsFirstIf ? "IF" : "ELSEIF";
                return $"📷 {keyword}  [ID = {ConditionId}]  →  PICK (bám & gắp)";
            }
        }
    }

    // ===================================================================================
    // ELSE BRANCH BLOCK: Dòng ELSE (fallback khi không match IF/ELSEIF nào) – cũng PICK trước
    // ===================================================================================
    public class ElseBranchBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.ElseBranch;
        public override string DisplaySummary => "📷 ELSE  →  PICK (bám & gắp)";
    }

    // ===================================================================================
    // END IF BLOCK: Kết thúc khối IF/ELSEIF/ELSE, trở về luồng chính
    // ===================================================================================
    public class EndIfBlock : ProgramBlock
    {
        public override ProgramBlockType BlockType => ProgramBlockType.EndIf;
        public override string DisplaySummary => "📷 END";
    }

}
