using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using UnityEngine.UI;
using TwinSight.Teleoperation;

// Adjacent operator panel. Buttons only request transitions; transport/backend owns state.
public class ArmLifecyclePanel : MonoBehaviour
{
    public TeleopWorkspaceView view;
    public Text status;
    readonly Dictionary<string, Button> buttons = new Dictionary<string, Button>();
    static readonly string[] Actions = { "confirm_parked", "initialize", "home", "enable", "disable", "park", "confirm_support", "shutdown", "reset_fault", "cancel" };
    static readonly string[] Labels = { "Supported PARK confirmed", "Initialize", "Home", "Enable teleoperation", "Disable teleoperation", "Park", "Resting on support confirmed", "Controlled shutdown", "Reset eligible fault", "Cancel operation" };
    public void Configure(TeleopWorkspaceView owner)
    {
        view = owner;
        if (!view || !view.videoCanvas) return;
        var root = view.videoCanvas.transform.Find("Arm lifecycle panel");
        if (!root) root = new GameObject("Arm lifecycle panel", typeof(RectTransform), typeof(CanvasRenderer), typeof(Image)).transform;
        root.SetParent(view.videoCanvas.transform, false); root.gameObject.layer = 5;
        var rect = root.GetComponent<RectTransform>(); rect.anchoredPosition = new Vector2(1050, 0); rect.sizeDelta = new Vector2(950, 1600);
        root.GetComponent<Image>().color = new Color(.025f,.04f,.055f,.97f);
        root.GetComponent<Image>().raycastTarget = false;
        var textRoot = root.Find("Lifecycle status");
        if (!textRoot) textRoot = new GameObject("Lifecycle status", typeof(RectTransform), typeof(CanvasRenderer), typeof(Text)).transform;
        textRoot.SetParent(root,false); textRoot.gameObject.layer = 5;
        status = textRoot.GetComponent<Text>(); Style(status, 26); status.alignment = TextAnchor.UpperLeft;
        status.rectTransform.anchoredPosition = new Vector2(0, 370); status.rectTransform.sizeDelta = new Vector2(880, 760);
        buttons.Clear();
        for (int i=0;i<Actions.Length;i++)
        {
            string action = Actions[i]; var child = root.Find(action);
            if (!child) child = new GameObject(action, typeof(RectTransform), typeof(CanvasRenderer), typeof(Image), typeof(Button)).transform;
            child.SetParent(root,false); child.gameObject.layer = 5;
            var r = child.GetComponent<RectTransform>(); r.anchoredPosition = new Vector2(0, -75-i*69); r.sizeDelta = new Vector2(850, 59);
            child.GetComponent<Image>().color = new Color(.12f,.22f,.28f);
            var b = child.GetComponent<Button>(); b.targetGraphic = child.GetComponent<Image>(); buttons[action]=b;
            if (Application.isPlaying) { b.onClick.RemoveAllListeners(); b.onClick.AddListener(()=>view.controls.RequestLifecycle(action, action=="confirm_parked"||action=="confirm_support")); }
            var label = child.Find("Label");
            if (!label) label = new GameObject("Label", typeof(RectTransform), typeof(CanvasRenderer), typeof(Text)).transform;
            label.SetParent(child,false); label.gameObject.layer = 5;
            var t = label.GetComponent<Text>(); Style(t, 25); t.alignment = TextAnchor.MiddleCenter; t.text = Labels[i]; t.rectTransform.sizeDelta=r.sizeDelta;
        }
        Refresh();
    }
    void Start() { if (view) Configure(view); }
    void LateUpdate() { Refresh(); }
    public void Refresh()
    {
        if (!view || !view.controls || !status) return;
        var s = view.controls.Lifecycle;
        foreach(var pair in buttons) pair.Value.interactable=s.Can(pair.Key);
        var b = new StringBuilder("ARM INITIALIZATION\n");
        b.Append(s.simulated?"SIMULATION":"PHYSICAL / capability limited").Append(" / ").Append(s.state).Append('\n');
        b.Append(s.operation).Append(" #").Append(s.operation_id).Append("  ").Append((s.progress*100).ToString("0")).Append("%\n");
        b.Append("Command trajectory: ").Append(s.command_complete?"complete":"pending").Append("\nPhysical arrival: ").Append(s.physical_arrival_verified?"verified":"unverified").Append('\n');
        b.Append("Position: ").Append(s.position_valid?s.position_source:"UNKNOWN").Append(" / encoder: ").Append(s.measured_available?"available":"unavailable").Append('\n');
        b.Append("Mechanical support: ").Append(s.support_confirmed?"confirmed":"unconfirmed").Append('\n');
        b.Append("PWM outputs: ").Append(s.outputs_enabled?"enabled":"disabled/unknown").Append(" / supply: ").Append(s.servo_power_known?(s.servo_power_on?"ON":"OFF"):"not observable").Append('\n');
        var p=s.power;
        b.Append("Voltage: ").Append(p!=null&&p.voltage_available?p.voltage_v.ToString("0.00")+" V":"unavailable");
        b.Append(" / current: ").Append(p!=null&&p.current_available?p.current_a.ToString("0.00")+" A":"unavailable").Append('\n');
        if(s.capabilities!=null) b.Append("Supply switch: ").Append(s.capabilities.servo_power_switch?"available":"unavailable").Append('\n');
        if(!string.IsNullOrEmpty(s.fault_reason)) b.Append(string.IsNullOrEmpty(s.fault_code)?"Status: ":"FAULT: ").Append(s.fault_code).Append(" / ").Append(s.fault_reason).Append('\n');
        if(s.torque_warnings!=null) foreach(string warning in s.torque_warnings)b.Append(warning).Append('\n');
        var gravity=view.controls.GetComponent<WorkspaceGravityWarnings>();
        if(gravity)b.Append(gravity.Status).Append('\n');
        b.Append(view.controls.LifecycleRequestStatus).Append("\nSupport confirmations require a real cradle in physical mode.\nSoftware STOP is not a physical emergency stop.");
        status.text=b.ToString();
    }
    static void Style(Text t,int size) { t.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf"); t.fontSize=size; t.color=Color.white; t.raycastTarget=false; }
}
