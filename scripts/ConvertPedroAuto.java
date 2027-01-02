import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JComboBox;
import javax.swing.JFileChooser;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JOptionPane;
import javax.swing.JPanel;
import javax.swing.JScrollPane;
import javax.swing.JSplitPane;
import javax.swing.JTextArea;
import javax.swing.JTextField;
import javax.swing.SwingUtilities;
import javax.swing.UIManager;
import javax.swing.event.DocumentEvent;
import javax.swing.event.DocumentListener;
import javax.swing.filechooser.FileNameExtensionFilter;
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.FlowLayout;
import java.awt.Font;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.Insets;
import java.awt.Toolkit;
import java.awt.datatransfer.DataFlavor;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Converts standard Pedro Pathing Visualizer Java output (or single-alliance BioBuzzAutos classes)
 * into a single combined Red/Blue {@code BioBuzzAutos} Java file matching the {@code ParkOnlyCorner}
 * pattern (constructor-initialized {@code Pose} fields + Red/Blue {@code @Autonomous} inner classes).
 *
 * <p>Run with no arguments to open the interactive UI, or pass CLI flags (see {@code --help}).
 */
public class ConvertPedroAuto {

    public enum TransformMode {
        ROTATE_AROUND("rotateAround(FIELD_CENTER, 180)"),
        MIRROR_X("mirrorX(FieldConstants.FIELD_X_MAX / 2)");

        private final String display;

        TransformMode(String display) {
            this.display = display;
        }

        public String expression() {
            return display;
        }

        @Override
        public String toString() {
            return display;
        }
    }

    public enum AllianceSide {
        RED, BLUE
    }

    public static class ConversionOptions {
        public String className;
        public String redOpModeName;
        public String blueOpModeName;
        public String redTeleOp = "TeleOp Red Alliance";
        public String blueTeleOp = "TeleOp Blue Alliance";
        public TransformMode transform = TransformMode.ROTATE_AROUND;
        public AllianceSide baseAlliance = AllianceSide.RED;
    }

    private static final String DEFAULT_PACKAGE = "org.firstinspires.ftc.teamcode.autos";
    private static final String AUTOS_REL_DIR = "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos";

    public static void main(String[] args) throws Exception {
        if (args.length == 0) {
            launchGui();
            return;
        }

        Path inputPath = null;
        Path outputPath = null;
        boolean useStdin = false;
        boolean inPlace = false;
        boolean toStdout = false;
        ConversionOptions options = new ConversionOptions();

        for (int i = 0; i < args.length; i++) {
            String arg = args[i];
            switch (arg) {
                case "--help":
                case "-h":
                    printHelp();
                    return;
                case "--gui":
                    launchGui();
                    return;
                case "--input":
                case "-i":
                    inputPath = Paths.get(requireArg(args, ++i, arg));
                    break;
                case "--stdin":
                    useStdin = true;
                    break;
                case "--output":
                case "-o":
                    outputPath = Paths.get(requireArg(args, ++i, arg));
                    break;
                case "--class-name":
                case "-c":
                    options.className = requireArg(args, ++i, arg);
                    break;
                case "--red-name":
                    options.redOpModeName = requireArg(args, ++i, arg);
                    break;
                case "--blue-name":
                    options.blueOpModeName = requireArg(args, ++i, arg);
                    break;
                case "--red-teleop":
                    options.redTeleOp = requireArg(args, ++i, arg);
                    break;
                case "--blue-teleop":
                    options.blueTeleOp = requireArg(args, ++i, arg);
                    break;
                case "--transform":
                case "-t":
                    String t = requireArg(args, ++i, arg).toLowerCase(Locale.ROOT);
                    if (t.equals("rotatearound") || t.equals("rotate")) {
                        options.transform = TransformMode.ROTATE_AROUND;
                    } else if (t.equals("mirrorx") || t.equals("mirror")) {
                        options.transform = TransformMode.MIRROR_X;
                    } else {
                        throw new IllegalArgumentException("Unknown --transform value: " + t + " (expected rotateAround or mirrorX)");
                    }
                    break;
                case "--base":
                case "-b":
                    String b = requireArg(args, ++i, arg).toLowerCase(Locale.ROOT);
                    if (b.equals("red")) {
                        options.baseAlliance = AllianceSide.RED;
                    } else if (b.equals("blue")) {
                        options.baseAlliance = AllianceSide.BLUE;
                    } else {
                        throw new IllegalArgumentException("Unknown --base value: " + b + " (expected red or blue)");
                    }
                    break;
                case "--in-place":
                    inPlace = true;
                    break;
                case "--stdout":
                    toStdout = true;
                    break;
                default:
                    if (!arg.startsWith("-") && inputPath == null) {
                        inputPath = Paths.get(arg);
                    } else {
                        throw new IllegalArgumentException("Unknown argument: " + arg);
                    }
                    break;
            }
        }

        if (inputPath == null && !useStdin) {
            System.err.println("Error: --input <file> or --stdin is required in CLI mode. Run with --help for usage or no arguments for GUI.");
            System.exit(1);
        }

        String source = useStdin
                ? new String(System.in.readAllBytes(), StandardCharsets.UTF_8)
                : Files.readString(inputPath, StandardCharsets.UTF_8);
        ConversionResult result = convert(source, options);

        if (toStdout) {
            System.out.print(result.convertedSource);
            return;
        }

        if (outputPath == null) {
            if (!useStdin && inPlace && result.className.equals(result.originalClassName)) {
                outputPath = inputPath;
            } else {
                Path parent = (inputPath != null && inputPath.getParent() != null)
                        ? inputPath.getParent()
                        : Paths.get(AUTOS_REL_DIR);
                outputPath = parent.resolve(result.className + ".java");
            }
        }

        if (outputPath.getParent() != null) {
            Files.createDirectories(outputPath.getParent());
        }
        Files.writeString(outputPath, result.convertedSource, StandardCharsets.UTF_8);
        System.out.println("Converted " + (useStdin ? "<stdin>" : inputPath) + " -> " + outputPath + " (" + result.poseCount + " poses)");
    }

    private static String requireArg(String[] args, int idx, String flag) {
        if (idx >= args.length) {
            throw new IllegalArgumentException("Missing value for " + flag);
        }
        return args[idx];
    }

    private static void printHelp() {
        System.out.println("Usage: ConvertPedroAuto [options]");
        System.out.println("  (no arguments)               Open interactive GUI converter");
        System.out.println("  --input, -i <path>           Input Pedro Visualizer .java file");
        System.out.println("  --stdin                      Read Pedro Visualizer Java code from standard input");
        System.out.println("  --output, -o <path>          Output .java file (defaults to <inputDir>/<ClassName>.java)");
        System.out.println("  --class-name, -c <Name>      Output Java class name");
        System.out.println("  --red-name <Name>            @Autonomous name for Red inner class");
        System.out.println("  --blue-name <Name>           @Autonomous name for Blue inner class");
        System.out.println("  --red-teleop <Name>          preselectTeleOp for Red (default: \"TeleOp Red Alliance\")");
        System.out.println("  --blue-teleop <Name>         preselectTeleOp for Blue (default: \"TeleOp Blue Alliance\")");
        System.out.println("  --transform, -t <mode>       rotateAround (default) | mirrorX");
        System.out.println("  --base, -b <red|blue>        Alliance of base coordinates (default: red)");
        System.out.println("  --in-place                   Overwrite input file if class name matches");
        System.out.println("  --stdout                     Print converted Java code to stdout");
    }

    // -------------------------------------------------------------------------
    // Core Conversion Logic
    // -------------------------------------------------------------------------

    public static class ConversionResult {
        public final String convertedSource;
        public final String originalClassName;
        public final String className;
        public final String redOpModeName;
        public final String blueOpModeName;
        public final int poseCount;

        public ConversionResult(
                String convertedSource,
                String originalClassName,
                String className,
                String redOpModeName,
                String blueOpModeName,
                int poseCount) {
            this.convertedSource = convertedSource;
            this.originalClassName = originalClassName;
            this.className = className;
            this.redOpModeName = redOpModeName;
            this.blueOpModeName = blueOpModeName;
            this.poseCount = poseCount;
        }
    }

    private static class PoseField {
        final String name;
        final String initializerExpr;
        final String trailingComment;
        final int declStart;
        final int declEnd; // exclusive (includes trailing comment if any, or up to ';')
        final String indent;

        PoseField(String name, String initializerExpr, String trailingComment, int declStart, int declEnd, String indent) {
            this.name = name;
            this.initializerExpr = initializerExpr;
            this.trailingComment = trailingComment;
            this.declStart = declStart;
            this.declEnd = declEnd;
            this.indent = indent;
        }
    }

    private static class Span {
        final int start;
        final int end;
        final String replacement;

        Span(int start, int end, String replacement) {
            this.start = start;
            this.end = end;
            this.replacement = replacement;
        }
    }

    public static class DetectedMetadata {
        public String originalClassName = "";
        public String suggestedClassName = "";
        public String originalAutonomousName = "";
        public String suggestedRedName = "";
        public String suggestedBlueName = "";
        public TransformMode detectedTransform = TransformMode.ROTATE_AROUND;
    }

    public static DetectedMetadata inspectMetadata(String rawSource) {
        String source = rawSource.replace("\r\n", "\n");
        String masked = maskCommentsAndStrings(source);

        DetectedMetadata meta = new DetectedMetadata();

        Matcher classMatcher = Pattern.compile("\\b(?:public\\s+)?class\\s+(\\w+)").matcher(masked);
        if (classMatcher.find()) {
            meta.originalClassName = classMatcher.group(1);
            meta.suggestedClassName = suggestCombinedClassName(meta.originalClassName);
        } else {
            meta.originalClassName = "GeneratedAuto";
            meta.suggestedClassName = "CombinedAuto";
        }

        Matcher autoMatcher = Pattern.compile("@Autonomous\\s*\\(([^)]*)\\)").matcher(source);
        if (autoMatcher.find()) {
            String argsText = autoMatcher.group(1);
            Matcher nameM = Pattern.compile("name\\s*=\\s*\"([^\"]+)\"").matcher(argsText);
            if (nameM.find()) {
                meta.originalAutonomousName = nameM.group(1);
            }
        }

        if (masked.contains(".mirrorX(")) {
            meta.detectedTransform = TransformMode.MIRROR_X;
        } else {
            meta.detectedTransform = TransformMode.ROTATE_AROUND;
        }

        String[] names = suggestOpModeNames(meta.originalAutonomousName, meta.suggestedClassName);
        meta.suggestedRedName = names[0];
        meta.suggestedBlueName = names[1];
        return meta;
    }

    public static ConversionResult convert(String rawSource, ConversionOptions options) {
        String lineSep = rawSource.contains("\r\n") ? "\r\n" : "\n";
        String source = rawSource.replace("\r\n", "\n");
        String masked = maskCommentsAndStrings(source);

        // Locate top-level class
        Matcher classMatcher = Pattern.compile("\\b(?:public\\s+)?class\\s+(\\w+)").matcher(masked);
        if (!classMatcher.find()) {
            throw new IllegalArgumentException("Could not find a Java class declaration in input.");
        }

        String originalClassName = classMatcher.group(1);
        int classKeywordStart = classMatcher.start();
        int classHeaderOpenBrace = findCharOutsideComments(masked, classMatcher.end(), '{');
        if (classHeaderOpenBrace < 0) {
            throw new IllegalArgumentException("Malformed class declaration: missing '{'.");
        }
        int classCloseBrace = findMatchingBrace(masked, classHeaderOpenBrace);
        if (classCloseBrace < 0) {
            throw new IllegalArgumentException("Malformed class body: missing matching '}'.");
        }

        // Check if this is a raw Pedro wrapper class containing `public static class Paths { ... }`
        String outerHeader = source.substring(classKeywordStart, classHeaderOpenBrace);
        String bodyText = source.substring(classHeaderOpenBrace + 1, classCloseBrace);
        String maskedBody = masked.substring(classHeaderOpenBrace + 1, classCloseBrace);

        boolean hasInnerAutonomous = Pattern.compile("@Autonomous\\b").matcher(maskedBody).find();
        if (hasInnerAutonomous) {
            throw new IllegalArgumentException(
                    "Input file already contains @Autonomous inner classes and appears to be already converted.");
        }

        boolean isWrapperPathsClass = !outerHeader.contains("extends")
                && Pattern.compile("\\bpublic\\s+static\\s+class\\s+Paths\\s*\\{").matcher(maskedBody).find()
                && !Pattern.compile("\\bPoseFactory\\b").matcher(maskedBody.substring(0, maskedBody.indexOf("Paths"))).find();

        int activeClassStart = classKeywordStart;
        int activeOpenBrace = classHeaderOpenBrace;
        int activeCloseBrace = classCloseBrace;

        if (isWrapperPathsClass) {
            Matcher innerPathsM = Pattern.compile("\\bpublic\\s+static\\s+class\\s+Paths\\s*\\{").matcher(masked);
            if (innerPathsM.find(classHeaderOpenBrace + 1)) {
                activeClassStart = innerPathsM.start();
                activeOpenBrace = innerPathsM.end() - 1;
                activeCloseBrace = findMatchingBrace(masked, activeOpenBrace);
            }
        }

        // Extract @Autonomous annotation preceding outer class (if any)
        String originalAutoName = "";
        int outerAutoStart = -1;
        int outerAutoEnd = -1;
        String preClassMasked = masked.substring(0, classKeywordStart);
        Matcher outerAutoM = Pattern.compile("@Autonomous\\b").matcher(preClassMasked);
        while (outerAutoM.find()) {
            int atPos = outerAutoM.start();
            // Make sure nothing other than whitespace/comments/other annotations sits between it and class
            int afterAnnot = skipAnnotation(masked, atPos);
            String between = masked.substring(afterAnnot, classKeywordStart).trim();
            if (between.isEmpty() || between.startsWith("@")) {
                outerAutoStart = atPos;
                outerAutoEnd = afterAnnot;
                String annotText = source.substring(atPos, afterAnnot);
                Matcher nm = Pattern.compile("name\\s*=\\s*\"([^\"]+)\"").matcher(annotText);
                if (nm.find()) {
                    originalAutoName = nm.group(1);
                }
            }
        }

        String targetClassName = (options.className != null && !options.className.isBlank())
                ? options.className.trim()
                : suggestCombinedClassName(originalClassName);
        if ("Paths".equals(targetClassName)) {
            throw new IllegalArgumentException(
                    "Output class name cannot be 'Paths' because it shadows com.pedropathing.api.Paths.");
        }

        String[] defaultNames = suggestOpModeNames(originalAutoName, targetClassName);
        String redName = (options.redOpModeName != null && !options.redOpModeName.isBlank())
                ? options.redOpModeName.trim()
                : defaultNames[0];
        String blueName = (options.blueOpModeName != null && !options.blueOpModeName.isBlank())
                ? options.blueOpModeName.trim()
                : defaultNames[1];

        // Scan top-level members inside the active class body
        List<Span> edits = new ArrayList<>();
        List<PoseField> poseFields = new ArrayList<>();
        List<String> pathMethodNames = new ArrayList<>();
        String poseFactoryVar = "poseFactory";
        String poseFactoryUnit = "degrees";
        boolean hasInitializeMethod = false;
        boolean hasGetAutoCommandMethod = false;
        int poseFactoryDeclEnd = -1;

        int pos = activeOpenBrace + 1;
        while (pos < activeCloseBrace) {
            pos = skipWhitespaceAndComments(source, pos, activeCloseBrace);
            if (pos >= activeCloseBrace) {
                break;
            }

            // Determine end of this top-level member (either ';' at depth 0, or '}' matching '{' at depth 0)
            int memberStart = pos;
            int memberEnd = findMemberEnd(masked, memberStart, activeCloseBrace);
            if (memberEnd < 0) {
                break;
            }

            String memberText = source.substring(memberStart, memberEnd);
            String memberMasked = masked.substring(memberStart, memberEnd);

            if (memberText.endsWith(";")) {
                // Field declaration
                Matcher pfMatcher = Pattern.compile(
                        "^\\s*(?:(?:private|protected|public)\\s+)?(?:final\\s+)?PoseFactory\\s+(\\w+)\\s*=([\\s\\S]*);$"
                ).matcher(memberMasked);

                if (pfMatcher.matches() && !Pattern.compile("\\bstatic\\b").matcher(memberMasked).find()) {
                    poseFactoryVar = pfMatcher.group(1);
                    String rhs = source.substring(memberStart + pfMatcher.start(2), memberStart + pfMatcher.end(2));
                    if (rhs.contains("PoseFactory.radians()")) {
                        poseFactoryUnit = "radians";
                    } else {
                        poseFactoryUnit = "degrees";
                    }

                    // Remove PoseFactory field line(s) cleanly (including trailing newline)
                    int removeStart = lineStart(source, memberStart);
                    int removeEnd = consumeLineEnd(source, memberEnd);
                    // Also remove stale "//Reminder: No pose factory rotation in red" immediately above if present
                    edits.add(new Span(removeStart, removeEnd, ""));
                    poseFactoryDeclEnd = removeEnd;
                } else {
                    Matcher poseMatcher = Pattern.compile(
                            "^(\\s*(?:(?:private|protected|public)\\s+)?(?:final\\s+)?Pose\\s+(\\w+)\\s*=)([\\s\\S]*);$"
                    ).matcher(memberMasked);

                    if (poseMatcher.matches() && !Pattern.compile("\\bstatic\\b").matcher(memberMasked).find()) {
                        String fieldName = poseMatcher.group(2);
                        String expr = source.substring(memberStart + poseMatcher.start(3), memberStart + poseMatcher.end(3)).trim();
                        String indent = extractIndent(source, memberStart);
                        String trailingComment = extractTrailingLineComment(source, memberEnd, activeCloseBrace);

                        poseFields.add(new PoseField(fieldName, expr, trailingComment, memberStart, memberEnd, indent));

                        int commentEnd = trailingComment.isEmpty()
                                ? memberEnd
                                : memberEnd + trailingComment.length();
                        if (isWrapperPathsClass) {
                            int ls = lineStart(source, memberStart);
                            String lead = source.substring(ls, memberStart);
                            if (lead.startsWith("    ")) {
                                edits.add(new Span(ls, memberStart, lead.substring(4)));
                            }
                        }
                        edits.add(new Span(memberStart, commentEnd, "private final Pose " + fieldName + ";"));
                    }
                }
            } else {
                // Method or block
                if (Pattern.compile("\\bvoid\\s+initialize\\s*\\(").matcher(memberMasked).find()) {
                    hasInitializeMethod = true;
                }
                if (Pattern.compile("\\bCommand\\s+getAutoCommand\\s*\\(").matcher(memberMasked).find()) {
                    hasGetAutoCommandMethod = true;
                }
                Matcher pathMethodM = Pattern.compile("\\bpublic\\s+Path\\s+(\\w+)\\s*\\(\\s*\\)").matcher(memberMasked);
                if (pathMethodM.find()) {
                    pathMethodNames.add(pathMethodM.group(1));
                }
                if (isWrapperPathsClass) {
                    String dedented = memberText.replaceAll("(?m)^    ", "");
                    edits.add(new Span(memberStart, memberEnd, dedented));
                    // Also dedent leading spaces on the memberStart line itself
                    int ls = lineStart(source, memberStart);
                    String lead = source.substring(ls, memberStart);
                    if (lead.startsWith("    ")) {
                        edits.add(new Span(ls, memberStart, lead.substring(4)));
                    }
                }
            }

            pos = memberEnd;
        }

        if (poseFields.isEmpty()) {
            throw new IllegalArgumentException("No initialized `Pose` member fields were found to move into the constructor.");
        }

        // Build constructor block
        StringBuilder ctor = new StringBuilder();
        ctor.append("\n\n    public ").append(targetClassName).append("(boolean isBlue) {\n");
        ctor.append("        super();\n");
        ctor.append("        PoseFactory ").append(poseFactoryVar).append(";\n");

        String baseFactoryExpr = "PoseFactory." + poseFactoryUnit + "()";
        String transformedFactoryExpr = baseFactoryExpr + "." + options.transform.expression();

        String blueExpr = (options.baseAlliance == AllianceSide.RED) ? transformedFactoryExpr : baseFactoryExpr;
        String redExpr = (options.baseAlliance == AllianceSide.RED) ? baseFactoryExpr : transformedFactoryExpr;

        ctor.append("        if (isBlue) {\n");
        ctor.append("            ").append(poseFactoryVar).append(" = ").append(blueExpr).append(";\n");
        ctor.append("        } else {\n");
        ctor.append("            ").append(poseFactoryVar).append(" = ").append(redExpr).append(";\n");
        ctor.append("        }\n\n");
        ctor.append("        // Initialize the path points\n");

        for (PoseField pf : poseFields) {
            String normalizedExpr = reindentContinuationLines(pf.initializerExpr, "                ");
            ctor.append("        ").append(pf.name).append(" = ").append(normalizedExpr).append(";");
            if (!pf.trailingComment.isEmpty()) {
                ctor.append(pf.trailingComment);
            }
            ctor.append("\n");
        }
        ctor.append("    }");

        // Insert constructor right after the last Pose field
        PoseField lastPose = poseFields.get(poseFields.size() - 1);
        int ctorInsertPos = lastPose.declEnd + (lastPose.trailingComment.isEmpty() ? 0 : lastPose.trailingComment.length());
        edits.add(new Span(ctorInsertPos, ctorInsertPos, ctor.toString()));

        // Remove @Autonomous(...) on outer class if present
        if (outerAutoStart >= 0) {
            int remStart = lineStart(source, outerAutoStart);
            int remEnd = consumeLineEnd(source, outerAutoEnd);
            edits.add(new Span(remStart, remEnd, ""));
        }

        // Update class header (rename & ensure `extends BioBuzzAutos`)
        if (isWrapperPathsClass) {
            // Replace everything from outer class start to inner Paths opening brace
            String newHeader = "public class " + targetClassName + " extends BioBuzzAutos {";
            edits.add(new Span(classKeywordStart, activeOpenBrace + 1, newHeader));
        } else {
            String headerText = source.substring(classKeywordStart, classHeaderOpenBrace);
            String updatedHeader = rewriteClassHeader(headerText, originalClassName, targetClassName);
            edits.add(new Span(classKeywordStart, classHeaderOpenBrace, updatedHeader));
        }

        // Build footer additions (optional initialize/getAutoCommand for raw Pedro exports + Red/Blue inner classes)
        StringBuilder footer = new StringBuilder();
        if (!hasInitializeMethod) {
            footer.append("\n    @Override\n");
            footer.append("    public void initialize() {\n");
            footer.append("        super.initialize();\n");
            footer.append("        follower.setPose(").append(poseFields.get(0).name).append(");\n");
            footer.append("    }\n");
        }
        if (!hasGetAutoCommandMethod) {
            footer.append("\n    @Override\n");
            footer.append("    public Command getAutoCommand() {\n");
            footer.append("        return new SequentialCommandGroup(\n");
            for (int i = 0; i < pathMethodNames.size(); i++) {
                footer.append("                drive.followPathCmd(").append(pathMethodNames.get(i)).append("())");
                if (i < pathMethodNames.size() - 1) {
                    footer.append(",");
                }
                footer.append("\n");
            }
            footer.append("        );\n");
            footer.append("    }\n");
        }

        footer.append("\n    @Autonomous(name = \"").append(escapeJavaString(redName))
                .append("\", group = \"Red\", preselectTeleOp = \"")
                .append(escapeJavaString(options.redTeleOp)).append("\")\n");
        footer.append("    public static class ").append(targetClassName).append("Red extends ").append(targetClassName).append(" {\n");
        footer.append("        public ").append(targetClassName).append("Red() {\n");
        footer.append("            super(false);\n");
        footer.append("        }\n");
        footer.append("    }\n\n");

        footer.append("    @Autonomous(name = \"").append(escapeJavaString(blueName))
                .append("\", group = \"Blue\", preselectTeleOp = \"")
                .append(escapeJavaString(options.blueTeleOp)).append("\")\n");
        footer.append("    public static class ").append(targetClassName).append("Blue extends ").append(targetClassName).append(" {\n");
        footer.append("        public ").append(targetClassName).append("Blue() {\n");
        footer.append("            super(true);\n");
        footer.append("        }\n");
        footer.append("    }\n");

        edits.add(new Span(activeCloseBrace, activeCloseBrace, footer.toString()));
        if (isWrapperPathsClass && activeCloseBrace < classCloseBrace) {
            edits.add(new Span(activeCloseBrace + 1, classCloseBrace + 1, ""));
        }

        // Apply all edits in reverse offset order
        String transformed = applySpans(source, edits);

        // Clean up stale reminder comment if present
        transformed = transformed.replaceAll("(?m)^//\\s*Reminder:\\s*No pose factory rotation in red\\s*\\n+", "");

        // Ensure required package & imports
        transformed = ensurePackageAndImports(transformed, options.transform, !hasInitializeMethod || !hasGetAutoCommandMethod);

        // Collapse excessive consecutive blank lines (3+ -> 2)
        transformed = transformed.replaceAll("\\n{3,}", "\n\n");

        if (!"\n".equals(lineSep)) {
            transformed = transformed.replace("\n", lineSep);
        }

        return new ConversionResult(transformed, originalClassName, targetClassName, redName, blueName, poseFields.size());
    }

    private static String rewriteClassHeader(String headerText, String oldName, String newName) {
        String updated = headerText.replaceFirst("\\bclass\\s+" + Pattern.quote(oldName) + "\\b", "class " + newName);
        if (!Pattern.compile("\\bextends\\b").matcher(updated).find()) {
            updated = updated.replaceFirst("(\\bclass\\s+" + Pattern.quote(newName) + "\\b)", "$1 extends BioBuzzAutos");
        } else if (Pattern.compile("\\bextends\\s+(?:OpMode|LinearOpMode)\\b").matcher(updated).find()) {
            updated = updated.replaceFirst("\\bextends\\s+(?:OpMode|LinearOpMode)\\b", "extends BioBuzzAutos");
        }
        return updated;
    }

    private static String ensurePackageAndImports(String code, TransformMode transform, boolean generatedOpModeMethods) {
        StringBuilder result = new StringBuilder(code);

        // Package declaration
        Matcher pkgM = Pattern.compile("(?m)^package\\s+([^;]+);").matcher(result);
        int importInsertPos = 0;
        String packageName = DEFAULT_PACKAGE;
        if (pkgM.find()) {
            String rawPkg = pkgM.group(1).trim();
            if (rawPkg.startsWith("pedroPathing") || rawPkg.startsWith("com.pedropathing")) {
                result.replace(pkgM.start(), pkgM.end(), "package " + DEFAULT_PACKAGE + ";");
                packageName = DEFAULT_PACKAGE;
                importInsertPos = pkgM.start() + ("package " + DEFAULT_PACKAGE + ";").length();
            } else {
                packageName = rawPkg;
                importInsertPos = pkgM.end();
            }
        } else {
            String pkgLine = "package " + DEFAULT_PACKAGE + ";\n\n";
            result.insert(0, pkgLine);
            importInsertPos = pkgLine.length() - 1;
        }

        // Collect existing imports
        Set<String> existingImports = new LinkedHashSet<>();
        Matcher impM = Pattern.compile("(?m)^import\\s+(?:static\\s+)?([^;]+);").matcher(result);
        int lastImportEnd = -1;
        while (impM.find()) {
            existingImports.add(impM.group(1).trim());
            lastImportEnd = impM.end();
        }

        List<String> needed = new ArrayList<>();
        needed.add("com.pedropathing.api.PoseFactory");
        needed.add("com.pedropathing.math.Pose");
        needed.add("com.pedropathing.paths.Path");
        needed.add("com.qualcomm.robotcore.eventloop.opmode.Autonomous");
        if (generatedOpModeMethods) {
            needed.add("com.arcrobotics.ftclib.command.Command");
            needed.add("com.arcrobotics.ftclib.command.SequentialCommandGroup");
            needed.add("com.pedropathing.api.Paths");
        }
        if (transform == TransformMode.MIRROR_X) {
            needed.add("org.firstinspires.ftc.teamcode.tools.FieldConstants");
        }
        if (!DEFAULT_PACKAGE.equals(packageName)) {
            needed.add(DEFAULT_PACKAGE + ".BioBuzzAutos");
        }

        List<String> missing = new ArrayList<>();
        for (String imp : needed) {
            if (!existingImports.contains(imp)) {
                missing.add("import " + imp + ";");
            }
        }

        if (!missing.isEmpty()) {
            String insertion = "\n" + String.join("\n", missing);
            if (lastImportEnd >= 0) {
                result.insert(lastImportEnd, insertion);
            } else {
                result.insert(importInsertPos, "\n" + insertion + "\n");
            }
        }

        return result.toString();
    }

    private static String applySpans(String source, List<Span> spans) {
        spans.sort((a, b) -> {
            int cmp = Integer.compare(b.start, a.start);
            if (cmp != 0) {
                return cmp;
            }
            return Integer.compare(b.end, a.end);
        });
        StringBuilder sb = new StringBuilder(source);
        for (Span span : spans) {
            sb.replace(span.start, span.end, span.replacement);
        }
        return sb.toString();
    }

    // -------------------------------------------------------------------------
    // Naming Helpers
    // -------------------------------------------------------------------------

    static String suggestCombinedClassName(String originalClassName) {
        if (originalClassName == null || originalClassName.isBlank()
                || originalClassName.equals("Paths")
                || originalClassName.equals("GeneratedPaths")) {
            return "CombinedAuto";
        }
        String candidate = originalClassName
                .replaceAll("(?<=[a-z0-9])(Red|Blue)(?=[A-Z0-9]|$)", "")
                .replaceAll("^(Red|Blue)(?=[A-Z])", "");
        if (candidate.isBlank() || candidate.equals(originalClassName)) {
            return originalClassName + "Combined";
        }
        return candidate;
    }

    static String[] suggestOpModeNames(String originalAutoName, String fallbackClassName) {
        if (originalAutoName != null && !originalAutoName.isBlank()) {
            if (Pattern.compile("(?i)\\b(Red|Blue)\\b").matcher(originalAutoName).find()) {
                String red = originalAutoName.replaceAll("(?i)\\b(Red|Blue)\\b", "Red");
                String blue = originalAutoName.replaceAll("(?i)\\b(Red|Blue)\\b", "Blue");
                return new String[]{red, blue};
            }
            return new String[]{originalAutoName + " Red", originalAutoName + " Blue"};
        }
        String human = camelToTitle(fallbackClassName);
        return new String[]{human + " Red", human + " Blue"};
    }

    private static String camelToTitle(String camel) {
        if (camel == null || camel.isBlank()) {
            return "Auto";
        }
        String spaced = camel.replaceAll("([a-z0-9])([A-Z])", "$1 $2");
        return Character.toUpperCase(spaced.charAt(0)) + spaced.substring(1);
    }

    // -------------------------------------------------------------------------
    // Java Lexing / Parsing Helpers
    // -------------------------------------------------------------------------

    private static String maskCommentsAndStrings(String s) {
        char[] out = s.toCharArray();
        int n = s.length();
        int i = 0;
        while (i < n) {
            char c = s.charAt(i);
            char next = (i + 1 < n) ? s.charAt(i + 1) : '\0';
            if (c == '/' && next == '/') {
                out[i] = ' ';
                out[i + 1] = ' ';
                i += 2;
                while (i < n && s.charAt(i) != '\n') {
                    out[i] = ' ';
                    i++;
                }
            } else if (c == '/' && next == '*') {
                out[i] = ' ';
                out[i + 1] = ' ';
                i += 2;
                while (i < n) {
                    if (s.charAt(i) == '*' && i + 1 < n && s.charAt(i + 1) == '/') {
                        out[i] = ' ';
                        out[i + 1] = ' ';
                        i += 2;
                        break;
                    }
                    if (s.charAt(i) != '\n') {
                        out[i] = ' ';
                    }
                    i++;
                }
            } else if (c == '"') {
                i++;
                while (i < n) {
                    char sc = s.charAt(i);
                    if (sc == '\\') {
                        out[i] = ' ';
                        if (i + 1 < n) {
                            out[i + 1] = ' ';
                        }
                        i += 2;
                        continue;
                    }
                    if (sc == '"') {
                        i++;
                        break;
                    }
                    if (sc != '\n') {
                        out[i] = ' ';
                    }
                    i++;
                }
            } else if (c == '\'') {
                i++;
                while (i < n) {
                    char sc = s.charAt(i);
                    if (sc == '\\') {
                        out[i] = ' ';
                        if (i + 1 < n) {
                            out[i + 1] = ' ';
                        }
                        i += 2;
                        continue;
                    }
                    if (sc == '\'') {
                        i++;
                        break;
                    }
                    if (sc != '\n') {
                        out[i] = ' ';
                    }
                    i++;
                }
            } else {
                i++;
            }
        }
        return new String(out);
    }

    private static int findCharOutsideComments(String masked, int from, char target) {
        for (int i = from; i < masked.length(); i++) {
            if (masked.charAt(i) == target) {
                return i;
            }
        }
        return -1;
    }

    private static int findMatchingBrace(String masked, int openBraceIdx) {
        int depth = 0;
        for (int i = openBraceIdx; i < masked.length(); i++) {
            char c = masked.charAt(i);
            if (c == '{') {
                depth++;
            } else if (c == '}') {
                depth--;
                if (depth == 0) {
                    return i;
                }
            }
        }
        return -1;
    }

    private static int skipAnnotation(String masked, int atPos) {
        int i = atPos + 1;
        while (i < masked.length() && (Character.isJavaIdentifierPart(masked.charAt(i)) || masked.charAt(i) == '.')) {
            i++;
        }
        int j = i;
        while (j < masked.length() && Character.isWhitespace(masked.charAt(j))) {
            j++;
        }
        if (j < masked.length() && masked.charAt(j) == '(') {
            int depth = 0;
            while (j < masked.length()) {
                char c = masked.charAt(j);
                if (c == '(') {
                    depth++;
                } else if (c == ')') {
                    depth--;
                    if (depth == 0) {
                        return j + 1;
                    }
                }
                j++;
            }
        }
        return i;
    }

    private static int skipWhitespaceAndComments(String source, int start, int limit) {
        int i = start;
        while (i < limit) {
            char c = source.charAt(i);
            if (Character.isWhitespace(c)) {
                i++;
            } else if (c == '/' && i + 1 < limit && source.charAt(i + 1) == '/') {
                i += 2;
                while (i < limit && source.charAt(i) != '\n') {
                    i++;
                }
            } else if (c == '/' && i + 1 < limit && source.charAt(i + 1) == '*') {
                i += 2;
                while (i < limit) {
                    if (source.charAt(i) == '*' && i + 1 < limit && source.charAt(i + 1) == '/') {
                        i += 2;
                        break;
                    }
                    i++;
                }
            } else {
                break;
            }
        }
        return i;
    }

    private static int findMemberEnd(String masked, int start, int limit) {
        int braceDepth = 0;
        int parenDepth = 0;
        for (int i = start; i < limit; i++) {
            char c = masked.charAt(i);
            if (c == '(') {
                parenDepth++;
            } else if (c == ')') {
                parenDepth = Math.max(0, parenDepth - 1);
            } else if (c == '{') {
                braceDepth++;
            } else if (c == '}') {
                braceDepth--;
                if (braceDepth == 0) {
                    return i + 1;
                }
            } else if (c == ';' && braceDepth == 0 && parenDepth == 0) {
                return i + 1;
            }
        }
        return -1;
    }

    private static int lineStart(String s, int pos) {
        int i = pos;
        while (i > 0 && s.charAt(i - 1) != '\n') {
            i--;
        }
        return i;
    }

    private static int consumeLineEnd(String s, int pos) {
        int i = pos;
        while (i < s.length() && (s.charAt(i) == ' ' || s.charAt(i) == '\t')) {
            i++;
        }
        if (i < s.length() && s.charAt(i) == '\n') {
            i++;
        }
        return i;
    }

    private static String extractIndent(String s, int pos) {
        int ls = lineStart(s, pos);
        StringBuilder sb = new StringBuilder();
        for (int i = ls; i < pos; i++) {
            char c = s.charAt(i);
            if (c == ' ' || c == '\t') {
                sb.append(c);
            } else {
                break;
            }
        }
        return sb.toString();
    }

    private static String extractTrailingLineComment(String s, int pos, int limit) {
        int i = pos;
        while (i < limit && (s.charAt(i) == ' ' || s.charAt(i) == '\t')) {
            i++;
        }
        if (i + 1 < limit && s.charAt(i) == '/' && s.charAt(i + 1) == '/') {
            int end = i;
            while (end < limit && s.charAt(end) != '\n') {
                end++;
            }
            return s.substring(pos, end);
        }
        return "";
    }

    private static String reindentContinuationLines(String expr, String contIndent) {
        String[] lines = expr.split("\n", -1);
        if (lines.length <= 1) {
            return expr;
        }
        StringBuilder sb = new StringBuilder(lines[0].trim());
        for (int i = 1; i < lines.length; i++) {
            sb.append("\n").append(contIndent).append(lines[i].trim());
        }
        return sb.toString();
    }

    private static String escapeJavaString(String s) {
        return s.replace("\\", "\\\\").replace("\"", "\\\"");
    }

    // -------------------------------------------------------------------------
    // Interactive Swing UI (launched when invoked with no arguments)
    // -------------------------------------------------------------------------

    private static void launchGui() {
        SwingUtilities.invokeLater(() -> {
            try {
                UIManager.setLookAndFeel(UIManager.getSystemLookAndFeelClassName());
            } catch (Exception ignored) {
            }

            JFrame frame = new JFrame("Pedro Visualizer -> Combined Red/Blue Auto Converter");
            frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
            frame.setSize(1080, 720);
            frame.setLocationRelativeTo(null);

            Path defaultAutosDir = Paths.get(AUTOS_REL_DIR);
            if (!Files.isDirectory(defaultAutosDir)) {
                defaultAutosDir = Paths.get(".").toAbsolutePath().normalize();
            }
            final Path initialDir = defaultAutosDir;

            JTextField inputFileField = new JTextField();
            JTextField classNameField = new JTextField("CombinedAuto");
            JTextField outputFileField = new JTextField(initialDir.resolve("CombinedAuto.java").toString());
            JTextField redNameField = new JTextField("Combined Auto Red");
            JTextField blueNameField = new JTextField("Combined Auto Blue");
            JComboBox<TransformMode> transformCombo = new JComboBox<>(TransformMode.values());
            JComboBox<AllianceSide> baseAllianceCombo = new JComboBox<>(AllianceSide.values());

            JTextArea inputArea = new JTextArea();
            inputArea.setFont(new Font(Font.MONOSPACED, Font.PLAIN, 12));
            JTextArea previewArea = new JTextArea();
            previewArea.setFont(new Font(Font.MONOSPACED, Font.PLAIN, 12));
            previewArea.setEditable(false);
            JLabel statusLabel = new JLabel("Browse a .java file, paste Pedro Visualizer code, or click Paste Clipboard.");

            final boolean[] suppressAutoUpdate = {false};
            final boolean[] classNameCustomized = {false};
            final boolean[] opModeNamesCustomized = {false};
            final String[] loadedAutoName = {""};

            Runnable refreshPreview = () -> {
                String src = inputArea.getText();
                if (src.isBlank()) {
                    previewArea.setText("");
                    statusLabel.setForeground(Color.DARK_GRAY);
                    statusLabel.setText("Browse a .java file, paste Pedro Visualizer code, or click Paste Clipboard.");
                    return;
                }
                try {
                    ConversionOptions opts = new ConversionOptions();
                    opts.className = classNameField.getText().trim();
                    opts.redOpModeName = redNameField.getText().trim();
                    opts.blueOpModeName = blueNameField.getText().trim();
                    opts.transform = (TransformMode) transformCombo.getSelectedItem();
                    opts.baseAlliance = (AllianceSide) baseAllianceCombo.getSelectedItem();

                    ConversionResult res = convert(src, opts);
                    previewArea.setText(res.convertedSource);
                    previewArea.setCaretPosition(0);
                    statusLabel.setForeground(new Color(0, 110, 40));
                    statusLabel.setText("Ready: " + res.poseCount + " Pose fields moved to constructor.");
                } catch (Exception ex) {
                    previewArea.setText("");
                    statusLabel.setForeground(new Color(170, 30, 30));
                    statusLabel.setText("Cannot convert: " + ex.getMessage());
                }
            };

            Runnable syncFieldsFromInput = () -> {
                String src = inputArea.getText();
                if (src.isBlank()) {
                    return;
                }
                suppressAutoUpdate[0] = true;
                try {
                    DetectedMetadata meta = inspectMetadata(src);
                    loadedAutoName[0] = meta.originalAutonomousName;
                    classNameField.setText(meta.suggestedClassName);
                    redNameField.setText(meta.suggestedRedName);
                    blueNameField.setText(meta.suggestedBlueName);
                    transformCombo.setSelectedItem(meta.detectedTransform);
                    classNameCustomized[0] = false;
                    opModeNamesCustomized[0] = false;

                    Path outDir = initialDir;
                    String inPathText = inputFileField.getText().trim();
                    if (!inPathText.isEmpty()) {
                        Path p = Paths.get(inPathText).getParent();
                        if (p != null) {
                            outDir = p;
                        }
                    }
                    outputFileField.setText(outDir.resolve(meta.suggestedClassName + ".java").toString());
                } finally {
                    suppressAutoUpdate[0] = false;
                }
                refreshPreview.run();
            };

            DocumentListener opModeNameListener = new DocumentListener() {
                @Override
                public void insertUpdate(DocumentEvent e) { onChange(); }
                @Override
                public void removeUpdate(DocumentEvent e) { onChange(); }
                @Override
                public void changedUpdate(DocumentEvent e) { onChange(); }

                private void onChange() {
                    if (!suppressAutoUpdate[0]) {
                        opModeNamesCustomized[0] = true;
                        refreshPreview.run();
                    }
                }
            };

            classNameField.getDocument().addDocumentListener(new DocumentListener() {
                @Override
                public void insertUpdate(DocumentEvent e) { updateFromClassName(); }
                @Override
                public void removeUpdate(DocumentEvent e) { updateFromClassName(); }
                @Override
                public void changedUpdate(DocumentEvent e) { updateFromClassName(); }

                private void updateFromClassName() {
                    if (suppressAutoUpdate[0]) {
                        return;
                    }
                    classNameCustomized[0] = true;
                    String cls = classNameField.getText().trim();
                    if (!cls.isEmpty()) {
                        suppressAutoUpdate[0] = true;
                        try {
                            Path dir = initialDir;
                            String currentOut = outputFileField.getText().trim();
                            if (!currentOut.isEmpty()) {
                                Path p = Paths.get(currentOut).getParent();
                                if (p != null) {
                                    dir = p;
                                }
                            }
                            outputFileField.setText(dir.resolve(cls + ".java").toString());
                            if (!opModeNamesCustomized[0] && loadedAutoName[0].isBlank()) {
                                String[] names = suggestOpModeNames("", cls);
                                redNameField.setText(names[0]);
                                blueNameField.setText(names[1]);
                            }
                        } finally {
                            suppressAutoUpdate[0] = false;
                        }
                    }
                    refreshPreview.run();
                }
            });
            redNameField.getDocument().addDocumentListener(opModeNameListener);
            blueNameField.getDocument().addDocumentListener(opModeNameListener);
            transformCombo.addActionListener(e -> refreshPreview.run());
            baseAllianceCombo.addActionListener(e -> refreshPreview.run());

            inputArea.getDocument().addDocumentListener(new DocumentListener() {
                @Override
                public void insertUpdate(DocumentEvent e) {
                    if (suppressAutoUpdate[0]) {
                        return;
                    }
                    if (!classNameCustomized[0] && inputFileField.getText().trim().isEmpty()) {
                        SwingUtilities.invokeLater(syncFieldsFromInput);
                    } else {
                        refreshPreview.run();
                    }
                }
                @Override
                public void removeUpdate(DocumentEvent e) {
                    if (!suppressAutoUpdate[0]) {
                        refreshPreview.run();
                    }
                }
                @Override
                public void changedUpdate(DocumentEvent e) {
                    if (!suppressAutoUpdate[0]) {
                        refreshPreview.run();
                    }
                }
            });

            JButton browseInputBtn = new JButton("Browse...");
            browseInputBtn.addActionListener(e -> {
                JFileChooser chooser = new JFileChooser(initialDir.toFile());
                chooser.setFileFilter(new FileNameExtensionFilter("Java Source Files (*.java)", "java"));
                if (chooser.showOpenDialog(frame) == JFileChooser.APPROVE_OPTION) {
                    Path selected = chooser.getSelectedFile().toPath();
                    inputFileField.setText(selected.toString());
                    try {
                        suppressAutoUpdate[0] = true;
                        inputArea.setText(Files.readString(selected, StandardCharsets.UTF_8));
                        inputArea.setCaretPosition(0);
                    } catch (IOException ex) {
                        JOptionPane.showMessageDialog(frame, "Failed to read file: " + ex.getMessage(),
                                "Read Error", JOptionPane.ERROR_MESSAGE);
                        return;
                    } finally {
                        suppressAutoUpdate[0] = false;
                    }
                    syncFieldsFromInput.run();
                }
            });

            JButton pasteClipboardBtn = new JButton("Paste Clipboard");
            pasteClipboardBtn.addActionListener(e -> {
                try {
                    Object data = Toolkit.getDefaultToolkit().getSystemClipboard().getData(DataFlavor.stringFlavor);
                    if (data instanceof String text && !text.isBlank()) {
                        inputFileField.setText("");
                        suppressAutoUpdate[0] = true;
                        try {
                            inputArea.setText(text);
                            inputArea.setCaretPosition(0);
                        } finally {
                            suppressAutoUpdate[0] = false;
                        }
                        syncFieldsFromInput.run();
                    } else {
                        JOptionPane.showMessageDialog(frame, "Clipboard does not contain text.",
                                "Paste Clipboard", JOptionPane.INFORMATION_MESSAGE);
                    }
                } catch (Exception ex) {
                    JOptionPane.showMessageDialog(frame, "Unable to read clipboard: " + ex.getMessage(),
                            "Paste Error", JOptionPane.ERROR_MESSAGE);
                }
            });

            JButton browseOutputBtn = new JButton("Browse...");
            browseOutputBtn.addActionListener(e -> {
                JFileChooser chooser = new JFileChooser(initialDir.toFile());
                chooser.setFileFilter(new FileNameExtensionFilter("Java Source Files (*.java)", "java"));
                if (!outputFileField.getText().trim().isEmpty()) {
                    chooser.setSelectedFile(Paths.get(outputFileField.getText().trim()).toFile());
                }
                if (chooser.showSaveDialog(frame) == JFileChooser.APPROVE_OPTION) {
                    outputFileField.setText(chooser.getSelectedFile().toPath().toString());
                }
            });

            JButton autoDetectBtn = new JButton("Auto-Detect Names");
            autoDetectBtn.addActionListener(e -> syncFieldsFromInput.run());

            JButton saveBtn = new JButton("Convert & Save");
            saveBtn.addActionListener(e -> {
                String outText = previewArea.getText();
                if (outText.isBlank()) {
                    JOptionPane.showMessageDialog(frame, "Nothing valid to save yet.",
                            "Validation Error", JOptionPane.WARNING_MESSAGE);
                    return;
                }
                String outPathStr = outputFileField.getText().trim();
                if (outPathStr.isEmpty()) {
                    JOptionPane.showMessageDialog(frame, "Please specify an output file path.",
                            "Validation Error", JOptionPane.WARNING_MESSAGE);
                    return;
                }
                Path outPath = Paths.get(outPathStr);
                if (Files.exists(outPath)) {
                    int choice = JOptionPane.showConfirmDialog(frame,
                            "File already exists:\n" + outPath + "\n\nOverwrite it?",
                            "Confirm Overwrite", JOptionPane.YES_NO_OPTION);
                    if (choice != JOptionPane.YES_OPTION) {
                        return;
                    }
                }
                try {
                    if (outPath.getParent() != null) {
                        Files.createDirectories(outPath.getParent());
                    }
                    Files.writeString(outPath, outText, StandardCharsets.UTF_8);
                    statusLabel.setForeground(new Color(0, 110, 40));
                    statusLabel.setText("Saved: " + outPath);
                    JOptionPane.showMessageDialog(frame, "Saved combined Red/Blue auto to:\n" + outPath,
                            "Conversion Complete", JOptionPane.INFORMATION_MESSAGE);
                } catch (IOException ex) {
                    JOptionPane.showMessageDialog(frame, "Failed to write file: " + ex.getMessage(),
                            "Write Error", JOptionPane.ERROR_MESSAGE);
                }
            });

            // Top form panel
            JPanel form = new JPanel(new GridBagLayout());
            form.setBorder(BorderFactory.createEmptyBorder(10, 10, 6, 10));
            GridBagConstraints gbc = new GridBagConstraints();
            gbc.insets = new Insets(3, 4, 3, 4);
            gbc.fill = GridBagConstraints.HORIZONTAL;

            gbc.gridy = 0; gbc.gridx = 0; gbc.weightx = 0;
            form.add(new JLabel("Input File (optional):"), gbc);
            gbc.gridx = 1; gbc.weightx = 1; gbc.gridwidth = 2;
            form.add(inputFileField, gbc);
            gbc.gridx = 3; gbc.weightx = 0; gbc.gridwidth = 1;
            JPanel inputBtnPanel = new JPanel(new FlowLayout(FlowLayout.RIGHT, 4, 0));
            inputBtnPanel.add(browseInputBtn);
            inputBtnPanel.add(pasteClipboardBtn);
            form.add(inputBtnPanel, gbc);

            gbc.gridy = 1; gbc.gridx = 0; gbc.weightx = 0;
            form.add(new JLabel("Output Class Name:"), gbc);
            gbc.gridx = 1; gbc.weightx = 0.5;
            form.add(classNameField, gbc);
            gbc.gridx = 2; gbc.weightx = 0;
            form.add(new JLabel("Transform:"), gbc);
            gbc.gridx = 3; gbc.weightx = 0.5;
            form.add(transformCombo, gbc);

            gbc.gridy = 2; gbc.gridx = 0; gbc.weightx = 0;
            form.add(new JLabel("Red OpMode Name:"), gbc);
            gbc.gridx = 1; gbc.weightx = 0.5;
            form.add(redNameField, gbc);
            gbc.gridx = 2; gbc.weightx = 0;
            form.add(new JLabel("Blue OpMode Name:"), gbc);
            gbc.gridx = 3; gbc.weightx = 0.5;
            form.add(blueNameField, gbc);

            gbc.gridy = 3; gbc.gridx = 0; gbc.weightx = 0;
            form.add(new JLabel("Base Coordinates:"), gbc);
            gbc.gridx = 1; gbc.weightx = 0.5;
            form.add(baseAllianceCombo, gbc);
            gbc.gridx = 2; gbc.weightx = 0;
            form.add(new JLabel("Output File:"), gbc);
            gbc.gridx = 3; gbc.weightx = 0.5;
            JPanel outPanel = new JPanel(new BorderLayout(4, 0));
            outPanel.add(outputFileField, BorderLayout.CENTER);
            outPanel.add(browseOutputBtn, BorderLayout.EAST);
            form.add(outPanel, gbc);

            // Center split pane
            JPanel leftPane = new JPanel(new BorderLayout(4, 4));
            leftPane.setBorder(BorderFactory.createTitledBorder("Input Pedro Visualizer Code"));
            leftPane.add(new JScrollPane(inputArea), BorderLayout.CENTER);

            JPanel rightPane = new JPanel(new BorderLayout(4, 4));
            rightPane.setBorder(BorderFactory.createTitledBorder("Generated Combined Red/Blue Java"));
            rightPane.add(new JScrollPane(previewArea), BorderLayout.CENTER);

            JSplitPane splitPane = new JSplitPane(JSplitPane.HORIZONTAL_SPLIT, leftPane, rightPane);
            splitPane.setResizeWeight(0.45);
            splitPane.setBorder(BorderFactory.createEmptyBorder(0, 10, 0, 10));

            // Bottom bar
            JPanel bottom = new JPanel(new BorderLayout(8, 0));
            bottom.setBorder(BorderFactory.createEmptyBorder(6, 10, 10, 10));
            bottom.add(statusLabel, BorderLayout.CENTER);

            JPanel buttons = new JPanel(new FlowLayout(FlowLayout.RIGHT, 8, 0));
            buttons.add(autoDetectBtn);
            buttons.add(saveBtn);
            bottom.add(buttons, BorderLayout.EAST);

            JPanel root = new JPanel(new BorderLayout());
            root.add(form, BorderLayout.NORTH);
            root.add(splitPane, BorderLayout.CENTER);
            root.add(bottom, BorderLayout.SOUTH);

            frame.setContentPane(root);
            frame.setVisible(true);
        });
    }
}
